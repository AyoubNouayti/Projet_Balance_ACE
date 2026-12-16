#include "stm32f4xx_hal_msp.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal_tim.h"
#include "stm32f4xx_hal_uart.h"
#include "stm32f4xx_hal_i2c.h"
#include "stm32f4xx_hal_gpio_ex.h"
#include "stm32f4xx_hal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ===========================================================
 * ENIB ACE - Groupe B-4 : balance a jauges + commande haptique
 *
 * Nouveautes par rapport a la version precedente :
 *  - la carte connait la position l de la masse (commande L envoyee
 *    par l'IHM) et corrige la masse elle-meme : la masse affichee ET
 *    l'angle du servo sont les memes quelle que soit la position ;
 *  - tare (T), etalonnage (C) et position des jauges (J) ;
 *  - servo dans le sens horaire, 270 deg pour 90 g ;
 *  - mesure plus stable : moyenne de tous les echantillons ADC
 *    sur 20 ms + filtre, et 50 trames/s au lieu de 10 ;
 *  - le poids du support bleu (porte-masses) est compense : la tare
 *    reste valable quand on deplace le support ;
 *  - zero automatique : au demarrage, puis suivi lent de la derive
 *    quand le plateau est vide et stable (plus besoin de retoucher
 *    le potentiometre a chaque fois).
 *
 * Trames envoyees (115200 bauds) :
 *  $D,t_ms,adc*16,Vm_uV,masse_dg,angle_ddeg
 *  $P,k*1000,tare_uV,masse_pleine_echelle_g,mode,x_jauges_dmm,l_mm,support_dg,l_tare_mm
 *  $OK,<cmd>   $ERR,<cmd>   $I,<message>
 *
 * Commandes recues (terminees par \n) :
 *  T        tare (support vide, a la position l actuelle)
 *  C90      etalonnage : 90 g poses a la position l actuelle (300 mm conseille)
 *  Z        support VIDE deplace a l court (ex. 100 mm) : memorise la lecture
 *  J90      puis 90 g dans le support au meme endroit : calcule la position
 *           des jauges ET le poids du support
 *  M35      poids du support en dixiemes de g (35 = 3,5 g)
 *  K75000   coefficient en g/V x 1000
 *  L100     position de la masse en mm
 *  X20      position des jauges en mm
 *  F90      masse qui donne 270 deg au servo
 *  S1 / S0  servo asservi / arret
 *  A135     servo en manuel a 135 deg
 *  ?        renvoie les parametres
 * =========================================================== */

/* ---------------- Reglages ---------------- */
#define FRAME_PERIOD_MS         20U      /* une trame toutes les 20 ms (50 Hz)          */
#define FILTRE_ALPHA            0.30f    /* filtre passe-bas (plus petit = plus lisse)  */
#define TARE_AUTO_TRAMES        25U      /* tare auto pendant 0,5 s au demarrage        */

#define L_LAME_MM               300.0f
#define L_ETALONNAGE_MM         300.0f   /* le coefficient k est defini pour 300 mm     */
#define X_JAUGES_DEFAUT_MM      15.0f    /* d'apres la photo ; affine par Z puis J90    */
#define K_DEFAUT_G_PAR_V        75.0f    /* ancien coefficient : refaire C90            */

#define SERVO_MIN_US            500.0f
#define SERVO_MAX_US            2500.0f
#define SERVO_MAX_DEG           270.0f
#define SERVO_SENS_HORAIRE      1        /* 1 = sens horaire, 0 = sens d'origine        */
#define SERVO_ZONE_MORTE_DEG    1.0f
#define MASSE_PLEINE_ECHELLE_G  90.0f    /* 90 g -> 270 deg                             */

#define ZERO_AUTO_FENETRE       25U      /* 0,5 s de mesures                            */
#define ZERO_AUTO_SEUIL_G       1.0f     /* suivi du zero seulement si |masse| < 1 g    */
#define ZERO_AUTO_STABLE_G      0.3f     /* ... et si la masse varie de moins de 0,3 g  */
#define ZERO_AUTO_GAIN          0.05f    /* vitesse du suivi                            */

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart2;

TIM_HandleTypeDef htim5;
I2C_HandleTypeDef hi2c1;

static volatile uint32_t tick_count = 0;

/* Etat de la mesure */
static float   k_g_par_v    = K_DEFAUT_G_PAR_V;
static float   v_tare       = 0.0f;
static float   v_filtre     = 0.0f;
static uint8_t filtre_init  = 0U;
static float   x_jauges_mm  = X_JAUGES_DEFAUT_MM;
static float   l_mm         = L_ETALONNAGE_MM;
static float   l_tare_mm    = L_ETALONNAGE_MM;  /* position du support lors de la tare */
static uint8_t l_tare_connue = 0U;               /* tare auto : position recue ensuite  */
static float   m_support_g  = 0.0f;             /* poids du support bleu               */
static float   z_lecture    = 0.0f;             /* lecture support vide (commande Z)   */
static float   z_l_mm       = -1.0f;
static float   hist_m[ZERO_AUTO_FENETRE];
static uint8_t hist_n = 0U, hist_i = 0U;
static float   masse_pe_g   = MASSE_PLEINE_ECHELLE_G;
static uint8_t mode_servo   = 1U;       /* 0 arret, 1 asservi, 2 manuel */
static float   angle_manuel = 0.0f;
static float   angle_servo  = 0.0f;
static uint32_t n_trames    = 0U;

/* ===========================================================
 * ADC sur PA0 (ADC1_IN0), conversion continue
 * =========================================================== */
static void adc_pa0_init(void)
{
	RCC->AHB1ENR |= (1U << 0);
	GPIOA->MODER |= (3U << (2 * 0));

	RCC->APB2ENR |= (1U << 8);

	ADC->CCR = (ADC->CCR & ~(3U << 16)) | (1U << 16);

	ADC1->SMPR2 |= (7U << 0);
	ADC1->SQR3 = 0U;
	ADC1->SQR1 = 0U;

	ADC1->CR2 |= (1U << 0);
	ADC1->CR2 |= (1U << 1);
	ADC1->CR2 |= (1U << 30);
}

static uint16_t adc_read_raw(void)
{
	while (!(ADC1->SR & (1U << 1))) { }
	return (uint16_t)ADC1->DR;
}

/* ===========================================================
 * USART2 (PA2/PA3 via le ST-Link)
 * Emission et reception par registres : la reception est surveillee
 * pendant l'emission, pour ne perdre aucune commande de l'IHM.
 * =========================================================== */
static void uart2_init(void)
{
	huart2.Instance          = USART2;
	huart2.Init.BaudRate     = 115200;
	huart2.Init.WordLength   = UART_WORDLENGTH_8B;
	huart2.Init.StopBits     = UART_STOPBITS_1;
	huart2.Init.Parity       = UART_PARITY_NONE;
	huart2.Init.Mode         = UART_MODE_TX_RX;
	huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
	huart2.Init.OverSampling = UART_OVERSAMPLING_16;

	HAL_UART_Init(&huart2);
}

#define CMD_MAX 24U
static char    cmd_buf[CMD_MAX];
static uint8_t cmd_len = 0U;
static char    cmd_prete_buf[CMD_MAX];
static uint8_t cmd_prete = 0U;

static void uart_poll_rx(void)
{
	uint32_t sr = USART2->SR;
	if (sr & ((1U << 5) | (1U << 3)))          /* RXNE ou ORE */
	{
		char c = (char)(USART2->DR & 0xFFU);   /* la lecture de DR efface aussi ORE */
		if (c == '\n' || c == '\r')
		{
			if (cmd_len > 0U && cmd_prete == 0U)
			{
				cmd_buf[cmd_len] = '\0';
				memcpy(cmd_prete_buf, cmd_buf, cmd_len + 1U);
				cmd_prete = 1U;
			}
			cmd_len = 0U;
		}
		else if (cmd_len < CMD_MAX - 1U)
		{
			cmd_buf[cmd_len++] = c;
		}
		else
		{
			cmd_len = 0U;                       /* commande trop longue : ignoree */
		}
	}
}

static void uart_envoyer(const char *s)
{
	while (*s)
	{
		while (!(USART2->SR & (1U << 7)))      /* attendre TXE */
		{
			uart_poll_rx();
		}
		USART2->DR = (uint8_t)*s++;
		uart_poll_rx();
	}
}

static char tx_buf[96];
#define ENVOYER(...) do { snprintf(tx_buf, sizeof(tx_buf), __VA_ARGS__); uart_envoyer(tx_buf); } while (0)

/* ===========================================================
 * Masse corrigee selon la position
 * La deformation au droit des jauges est proportionnelle a
 * m x (l - x_jauges). Le coefficient k est defini pour l = 300 mm,
 * donc on ramene la mesure a 300 mm.
 * =========================================================== */
static float facteur_l(float l)
{
	float bras = l - x_jauges_mm;
	if (bras < 5.0f)
	{
		bras = 5.0f;
	}
	return (L_ETALONNAGE_MM - x_jauges_mm) / bras;
}

static float facteur_position(void)
{
	return facteur_l(l_mm);
}

/* Lecture brute ramenee a 300 mm (g), par rapport a la tare */
static float lecture_300(void)
{
	return (v_filtre - v_tare) * k_g_par_v;
}

/* La tare a ete faite avec le support (masse m_s) a l_tare.
 * Quand le support est a l, il pese m_s x f(l_tare)/f(l) "vu de 300 mm" :
 * on retire donc sa contribution pour n'afficher que la masse posee. */
static float masse_g(void)
{
	float f  = facteur_position();
	float ft = facteur_l(l_tare_mm);
	return lecture_300() * f + m_support_g * (f / ft - 1.0f);
}

/* ===========================================================
 * Servomoteur (TIM4 CH3 sur PB8, 50 Hz)
 * =========================================================== */
static void servo_set_angle_deg(float angle_deg)
{
	if (angle_deg < 0.0f)          { angle_deg = 0.0f; }
	if (angle_deg > SERVO_MAX_DEG) { angle_deg = SERVO_MAX_DEG; }
#if SERVO_SENS_HORAIRE
	angle_deg = SERVO_MAX_DEG - angle_deg;   /* inversion du sens de rotation */
#endif
	float pulse_us = SERVO_MIN_US + angle_deg * (SERVO_MAX_US - SERVO_MIN_US) / SERVO_MAX_DEG;
	htim4.Instance->CCR3 = (uint32_t)(pulse_us + 0.5f);
}

static void servo_pwm_init(void)
{
	__HAL_RCC_TIM4_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	GPIO_InitTypeDef gpio_init;
	gpio_init.Pin       = GPIO_PIN_8;
	gpio_init.Mode      = GPIO_MODE_AF_PP;
	gpio_init.Pull      = GPIO_NOPULL;
	gpio_init.Speed     = GPIO_SPEED_FREQ_LOW;
	gpio_init.Alternate = GPIO_AF2_TIM4;
	HAL_GPIO_Init(GPIOB, &gpio_init);

	htim4.Instance = TIM4;
	htim4.Init.Prescaler         = (sysclks.apb1_timer_freq / 1000000U) - 1U;
	htim4.Init.CounterMode       = 0U;
	htim4.Init.Period            = 19999U;
	HAL_TIM_PWM_Init(&htim4);

	HAL_TIM_PWM_ConfigChannel(&htim4, 3U, 0U, 1U);
	HAL_TIM_PWM_Start(&htim4);

	servo_set_angle_deg(0.0f);
}

static void servo_mettre_a_jour(float masse)
{
	float cible;
	if (mode_servo == 1U)
	{
		cible = masse * SERVO_MAX_DEG / masse_pe_g;
	}
	else if (mode_servo == 2U)
	{
		cible = angle_manuel;
	}
	else
	{
		cible = 0.0f;
	}
	if (cible < 0.0f)          { cible = 0.0f; }
	if (cible > SERVO_MAX_DEG) { cible = SERVO_MAX_DEG; }

	float ecart = cible - angle_servo;
	if (ecart < 0.0f) { ecart = -ecart; }
	if (ecart >= SERVO_ZONE_MORTE_DEG || cible == 0.0f || cible == SERVO_MAX_DEG)
	{
		angle_servo = cible;
		servo_set_angle_deg(angle_servo);
	}
}

/* ===========================================================
 * Commandes de l'IHM
 * =========================================================== */
static void envoyer_parametres(void)
{
	ENVOYER("$P,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
	        (int)(k_g_par_v * 1000.0f), (int)(v_tare * 1e6f), (int)masse_pe_g,
	        (int)mode_servo, (int)(x_jauges_mm * 10.0f + 0.5f), (int)l_mm,
	        (int)(m_support_g * 10.0f + 0.5f), (int)l_tare_mm);
}

static void traiter_commande(const char *c)
{
	char code = c[0];
	if (code >= 'a' && code <= 'z')
	{
		code = (char)(code - 'a' + 'A');
	}
	int32_t v = (int32_t)strtol(c + 1, NULL, 10);
	float dv = v_filtre - v_tare;
	uint8_t ok = 1U;

	switch (code)
	{
		case 'T':
			v_tare = v_filtre;
			l_tare_mm = l_mm;
			l_tare_connue = 1U;
			hist_n = 0U;
			break;

		case 'C':   /* masse connue v (g) posee a la position l actuelle */
		{
			float f  = facteur_position();
			float ft = facteur_l(l_tare_mm);
			float utile = (float)v - m_support_g * (f / ft - 1.0f);
			if (v > 0 && (dv > 0.002f || dv < -0.002f))
			{
				k_g_par_v = utile / (dv * f);
			}
			else
			{
				ok = 0U;
			}
			break;
		}

		case 'Z':   /* support VIDE deplace a une position courte */
		{
			float ecart = l_mm - l_tare_mm;
			if (ecart < 0.0f) { ecart = -ecart; }
			if (ecart >= 50.0f)
			{
				z_lecture = lecture_300();
				z_l_mm = l_mm;
			}
			else
			{
				ok = 0U;
			}
			break;
		}

		case 'J':   /* puis masse v (g) dans le support, meme position que Z */
		{
			float M = (float)v;
			float d = lecture_300() - z_lecture;     /* effet de la masse seule, vu de 300 mm */
			float den = M - d;
			float ecart = l_mm - z_l_mm;
			if (ecart < 0.0f) { ecart = -ecart; }
			if (v > 0 && z_l_mm > 0.0f && ecart < 1.0f && (den > 0.5f || den < -0.5f))
			{
				float xj = (M * l_mm - L_ETALONNAGE_MM * d) / den;
				if (xj >= 0.0f && xj < l_mm - 10.0f)
				{
					x_jauges_mm = xj;
					/* lecture support vide = m_s (l - l_tare) / (300 - xj) */
					float ms = z_lecture * (L_ETALONNAGE_MM - xj) / (z_l_mm - l_tare_mm);
					m_support_g = (ms > 0.0f) ? ms : 0.0f;
				}
				else
				{
					ok = 0U;
				}
			}
			else
			{
				ok = 0U;
			}
			break;
		}

		case 'M':
			if (v >= 0 && v < 2000) { m_support_g = (float)v / 10.0f; } else { ok = 0U; }
			break;

		case 'K':
			if (v != 0) { k_g_par_v = (float)v / 1000.0f; } else { ok = 0U; }
			break;

		case 'L':
			if (v >= 0 && v <= (int32_t)L_LAME_MM)
			{
				l_mm = (float)v;
				if (l_tare_connue == 0U)
				{
					l_tare_mm = l_mm;      /* la tare auto a ete faite ici */
					l_tare_connue = 1U;
				}
			}
			else
			{
				ok = 0U;
			}
			break;

		case 'X':
			if (v >= 0 && v < 200) { x_jauges_mm = (float)v; } else { ok = 0U; }
			break;

		case 'F':
			if (v >= 5) { masse_pe_g = (float)v; } else { ok = 0U; }
			break;

		case 'S':
			mode_servo = (v == 1) ? 1U : 0U;
			break;

		case 'A':
			if (v >= 0 && v <= (int32_t)SERVO_MAX_DEG)
			{
				mode_servo = 2U;
				angle_manuel = (float)v;
			}
			else
			{
				ok = 0U;
			}
			break;

		case '?':
			break;

		default:
			ok = 0U;
			break;
	}

	if (code != '?')
	{
		ENVOYER(ok ? "$OK,%c\r\n" : "$ERR,%c\r\n", code);
	}
	envoyer_parametres();
}

/* ===========================================================
 * Callbacks
 * =========================================================== */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	switch (GPIO_Pin)
	{
		default:
			break;
	}
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM2)
	{
		HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_7);
		tick_count++;
	}
}

/* TIM2 : base 10 kHz (0,1 ms), periode = period_ms */
static void tim2_periodic_init(uint32_t period_ms)
{
	uint32_t timer_clk = sysclks.apb1_timer_freq;

	htim2.Instance       = TIM2;
	htim2.Init.Prescaler = (timer_clk / 10000U) - 1U;
	htim2.Init.Period    = (period_ms * 10U) - 1U;

	HAL_TIM_Base_Init(&htim2);
	HAL_TIM_Base_Start_IT(&htim2);
}

/* =========================================================== */
int main()
{
	HAL_Init();
	HAL_MspInit();

	tim2_periodic_init(FRAME_PERIOD_MS);
	adc_pa0_init();
	uart2_init();
	servo_pwm_init();

	ENVOYER("\r\n$I,balance B-4 prete (laisser la lame a vide 1 s)\r\n");

	uint32_t somme = 0U;
	uint32_t n = 0U;

	while (1)
	{
		/* 1) on accumule tous les echantillons ADC entre deux trames */
		somme += adc_read_raw();
		n++;

		/* 2) commandes de l'IHM */
		uart_poll_rx();
		if (cmd_prete)
		{
			char cmd[CMD_MAX];
			memcpy(cmd, cmd_prete_buf, CMD_MAX);
			cmd_prete = 0U;
			traiter_commande(cmd);
		}

		/* 3) toutes les 20 ms : moyenne, filtre, masse, servo, trame */
		if (tick_count != 0U)
		{
			tick_count = 0U;
			if (n == 0U)
			{
				continue;
			}
			float brut = (float)somme / (float)n;
			somme = 0U;
			n = 0U;

			float v = brut * 3.3f / 4095.0f;
			if (filtre_init == 0U)
			{
				v_filtre = v;
				filtre_init = 1U;
			}
			else
			{
				v_filtre += (v - v_filtre) * FILTRE_ALPHA;
			}

			n_trames++;
			if (n_trames <= TARE_AUTO_TRAMES)
			{
				v_tare = v_filtre;                  /* tare automatique au demarrage */
			}

			float m = masse_g();

			/* zero automatique : corrige lentement la derive quand le support est vide */
			hist_m[hist_i] = m;
			hist_i = (uint8_t)((hist_i + 1U) % ZERO_AUTO_FENETRE);
			if (hist_n < ZERO_AUTO_FENETRE) { hist_n++; }
			if (hist_n == ZERO_AUTO_FENETRE && n_trames > TARE_AUTO_TRAMES)
			{
				float mn = hist_m[0], mx = hist_m[0];
				for (uint8_t i = 1U; i < ZERO_AUTO_FENETRE; i++)
				{
					if (hist_m[i] < mn) { mn = hist_m[i]; }
					if (hist_m[i] > mx) { mx = hist_m[i]; }
				}
				float kf = k_g_par_v * facteur_position();
				if ((mx - mn) < ZERO_AUTO_STABLE_G && m < ZERO_AUTO_SEUIL_G && m > -ZERO_AUTO_SEUIL_G
				    && (kf > 1.0f || kf < -1.0f))
				{
					v_tare += ZERO_AUTO_GAIN * m / kf;
					m = masse_g();
				}
			}

			servo_mettre_a_jour(m);

			ENVOYER("$D,%d,%d,%d,%d,%d\r\n",
			        (int)(n_trames * FRAME_PERIOD_MS),
			        (int)(brut * 16.0f),
			        (int)(v_filtre * 1e6f),
			        (int)(m * 10.0f + (m >= 0.0f ? 0.5f : -0.5f)),
			        (int)(angle_servo * 10.0f + 0.5f));
		}
	}

	return 0;
}
