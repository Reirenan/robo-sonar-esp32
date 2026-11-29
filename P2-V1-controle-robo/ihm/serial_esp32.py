import json
import threading
import time

import serial
import serial.tools.list_ports


class ESP32Serial:
    def __init__(self):
        self.serial = None
        self.pendencia = bytearray()
        self._escrita = threading.Lock()
        self._ping = None
        self._prazo_ping = 0.0
        self.erro_ping = None

    @staticmethod
    def listar_portas():
        return [
            porta.device
            for porta in serial.tools.list_ports.comports()
            if porta.hwid.upper().startswith("BTHENUM")
            and "00001101-0000-1000-8000-00805F9B34FB" in porta.hwid.upper()
            # O Windows usa endereço remoto zerado na porta de entrada.
            and "&000000000000_" not in porta.hwid
        ]

    def conectar(self, porta, baudrate=115200):
        if porta not in self.listar_portas():
            raise serial.SerialException("Selecione uma porta COM Bluetooth SPP.")
        self.desconectar()
        self.serial = serial.Serial(port=porta, baudrate=baudrate, timeout=0, write_timeout=0.5)

    def conectado(self):
        return self.serial is not None and self.serial.is_open

    def enviar(self, comando, **parametros):
        linha = json.dumps({"comando": comando, **parametros}) + "\n"
        with self._escrita:
            if not self.conectado():
                raise serial.SerialException("ESP32 não conectado.")
            self.serial.write(linha.encode("utf-8"))

    def manter_ensaio(self):
        self._prazo_ping = time.monotonic() + 1.5
        if self._ping is None:
            parar = threading.Event()
            self._ping = parar
            threading.Thread(target=self._enviar_ping, args=(parar,), daemon=True).start()

    def interromper_ping(self):
        if self._ping is not None:
            self._ping.set()
            self._ping = None
        self.erro_ping = None

    def _enviar_ping(self, parar):
        while not parar.is_set() and time.monotonic() < self._prazo_ping:
            try:
                with self._escrita:
                    if parar.is_set() or not self.conectado():
                        return
                    self.serial.write(b'{"comando":"PING"}\n')
            except serial.SerialTimeoutException:
                # Um atraso isolado não encerra o ensaio.
                pass
            except OSError as erro:
                if not parar.is_set():
                    self.erro_ping = erro
                return
            parar.wait(0.3)
        if not parar.is_set():
            self.erro_ping = TimeoutError("O supervisório ficou sem atualizar durante o ensaio.")

    def receber(self):
        self.pendencia.extend(self.serial.read(min(self.serial.in_waiting, 8192)))
        linhas = self.pendencia.split(b"\n")
        self.pendencia = linhas.pop()
        if len(self.pendencia) > 8192:
            self.pendencia.clear()
        for linha in linhas:
            try:
                mensagem = json.loads(linha)
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if isinstance(mensagem, dict):
                yield mensagem

    def desconectar(self):
        self.interromper_ping()
        with self._escrita:
            porta = self.serial
            self.serial = None
            self.pendencia.clear()
            if porta is not None and porta.is_open:
                porta.close()
