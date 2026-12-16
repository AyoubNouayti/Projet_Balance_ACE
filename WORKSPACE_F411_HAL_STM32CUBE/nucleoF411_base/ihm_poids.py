"""Interface série pour afficher les mesures de la Nucleo F411."""

from __future__ import annotations

import queue
import re
import threading
import tkinter as tk
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports


MAX_WEIGHT_G = 90
BAUD_RATE = 115200
TELEMETRY_PATTERN = re.compile(
    r"brut=(?P<raw>\d+)\s+"
    r"volts=(?P<volts>\d+(?:[.,]\d+)?)\s+"
    r"poids=(?P<weight>\d+(?:[.,]\d+)?)\s*g\s+"
    r"angle=(?P<angle>\d+)\s*deg",
    re.IGNORECASE,
)


def parse_telemetry(line: str) -> dict[str, int | float] | None:
    """Extrait les quatre mesures d'une ligne envoyée par le firmware."""
    match = TELEMETRY_PATTERN.search(line)
    if match is None:
        return None

    return {
        "raw": int(match.group("raw")),
        "volts": float(match.group("volts").replace(",", ".")),
        "weight": float(match.group("weight").replace(",", ".")),
        "angle": int(match.group("angle")),
    }


class WeightMonitor:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Mesure du poids - Nucleo F411")
        self.root.minsize(480, 370)

        self.messages: queue.Queue[tuple[str, object]] = queue.Queue()
        self.stop_event = threading.Event()
        self.reader_thread: threading.Thread | None = None
        self.connection: serial.Serial | None = None

        self.port_var = tk.StringVar()
        self.status_var = tk.StringVar(value="Déconnecté")
        self.weight_var = tk.StringVar(value="-- g")
        self.voltage_var = tk.StringVar(value="-- V")
        self.raw_var = tk.StringVar(value="--")
        self.angle_var = tk.StringVar(value="--°")
        self.alarm_var = tk.StringVar(value="En attente des mesures")

        self._build_ui()
        self.refresh_ports()
        self.root.after(100, self._process_messages)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def _build_ui(self) -> None:
        frame = ttk.Frame(self.root, padding=18)
        frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(
            frame, text="Suivi du poids", font=("Segoe UI", 18, "bold")
        ).pack(pady=(0, 12))

        serial_frame = ttk.Frame(frame)
        serial_frame.pack(fill=tk.X, pady=(0, 14))
        ttk.Label(serial_frame, text="Port série :").pack(side=tk.LEFT)
        self.port_box = ttk.Combobox(
            serial_frame, textvariable=self.port_var, state="readonly", width=16
        )
        self.port_box.pack(side=tk.LEFT, padx=6)
        ttk.Button(serial_frame, text="Actualiser", command=self.refresh_ports).pack(
            side=tk.LEFT, padx=3
        )
        self.connect_button = ttk.Button(
            serial_frame, text="Connecter", command=self.connect
        )
        self.connect_button.pack(side=tk.LEFT, padx=3)
        self.disconnect_button = ttk.Button(
            serial_frame, text="Déconnecter", command=self.disconnect, state=tk.DISABLED
        )
        self.disconnect_button.pack(side=tk.LEFT, padx=3)

        ttk.Label(frame, textvariable=self.status_var).pack(anchor=tk.W, pady=(0, 8))

        self.weight_label = ttk.Label(
            frame, textvariable=self.weight_var, font=("Segoe UI", 34, "bold")
        )
        self.weight_label.pack(pady=5)

        values = ttk.Frame(frame)
        values.pack(fill=tk.X, pady=8)
        ttk.Label(values, text="Tension mesurée").grid(row=0, column=0, sticky=tk.W)
        ttk.Label(values, textvariable=self.voltage_var).grid(
            row=0, column=1, sticky=tk.E
        )
        ttk.Label(values, text="Valeur ADC").grid(row=1, column=0, sticky=tk.W)
        ttk.Label(values, textvariable=self.raw_var).grid(
            row=1, column=1, sticky=tk.E
        )
        ttk.Label(values, text="Angle du servo").grid(row=2, column=0, sticky=tk.W)
        ttk.Label(values, textvariable=self.angle_var).grid(
            row=2, column=1, sticky=tk.E
        )
        values.columnconfigure(0, weight=1)
        values.columnconfigure(1, weight=1)

        self.alarm_label = tk.Label(
            frame,
            textvariable=self.alarm_var,
            font=("Segoe UI", 14, "bold"),
            padx=10,
            pady=10,
            bg="#e8e8e8",
            fg="#333333",
        )
        self.alarm_label.pack(fill=tk.X, pady=(16, 0))

        ttk.Label(
            frame, text=f"Seuil d'alerte : poids supérieur à {MAX_WEIGHT_G} g"
        ).pack(anchor=tk.CENTER, pady=(10, 0))

    def refresh_ports(self) -> None:
        ports = list(list_ports.comports())
        port_names = [port.device for port in ports]
        self.port_box.configure(values=port_names)
        if self.port_var.get() not in port_names:
            self.port_var.set(port_names[0] if port_names else "")
        if not port_names and self.connection is None:
            self.status_var.set("Aucun port série détecté")

    def connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror(
                "Port série manquant", "Sélectionnez le port COM de la carte."
            )
            return
        if self.reader_thread is not None and self.reader_thread.is_alive():
            return

        self.stop_event.clear()
        self.status_var.set(f"Connexion à {port}…")
        self.connect_button.configure(state=tk.DISABLED)
        self.reader_thread = threading.Thread(
            target=self._read_serial, args=(port,), daemon=True
        )
        self.reader_thread.start()

    def _read_serial(self, port: str) -> None:
        try:
            with serial.Serial(port, BAUD_RATE, timeout=0.25) as connection:
                self.connection = connection
                self.messages.put(("connected", port))
                while not self.stop_event.is_set():
                    line = connection.readline().decode("utf-8", errors="replace").strip()
                    if line:
                        data = parse_telemetry(line)
                        if data is not None:
                            self.messages.put(("measurement", data))
        except (serial.SerialException, OSError) as error:
            if not self.stop_event.is_set():
                self.messages.put(("error", str(error)))
        finally:
            self.connection = None
            self.messages.put(("disconnected", None))

    def _process_messages(self) -> None:
        while True:
            try:
                kind, payload = self.messages.get_nowait()
            except queue.Empty:
                break

            if kind == "connected":
                self.status_var.set(f"Connecté à {payload} — {BAUD_RATE} bauds")
                self.connect_button.configure(state=tk.DISABLED)
                self.disconnect_button.configure(state=tk.NORMAL)
            elif kind == "measurement":
                self._show_measurement(payload)
            elif kind == "error":
                self.status_var.set("Erreur de connexion")
                messagebox.showerror("Erreur série", str(payload))
            elif kind == "disconnected":
                self.connect_button.configure(state=tk.NORMAL)
                self.disconnect_button.configure(state=tk.DISABLED)
                if not self.stop_event.is_set():
                    self.status_var.set("Déconnecté")

        self.root.after(100, self._process_messages)

    def _show_measurement(self, data: object) -> None:
        if not isinstance(data, dict):
            return

        weight = float(data["weight"])
        self.weight_var.set(f"{weight:.1f} g")
        self.voltage_var.set(f"{float(data['volts']):.3f} V")
        self.raw_var.set(str(data["raw"]))
        self.angle_var.set(f"{data['angle']}°")

        if weight > MAX_WEIGHT_G:
            self.alarm_var.set("ERREUR : poids supérieur à 90 g")
            self.alarm_label.configure(bg="#b00020", fg="white")
        else:
            self.alarm_var.set("Mesure normale")
            self.alarm_label.configure(bg="#d8f3dc", fg="#1b5e20")

    def disconnect(self) -> None:
        self.stop_event.set()
        if self.connection is not None:
            self.connection.close()
        self.status_var.set("Déconnexion…")

    def close(self) -> None:
        self.stop_event.set()
        if self.connection is not None:
            self.connection.close()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    WeightMonitor(root)
    root.mainloop()


if __name__ == "__main__":
    main()
