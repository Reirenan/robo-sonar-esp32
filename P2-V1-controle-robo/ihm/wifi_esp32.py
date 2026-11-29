import json
import select
import socket
import threading
import time
from concurrent.futures import ThreadPoolExecutor, as_completed

# O ESP recebe IP automático do hotspot; o mDNS mantém este nome estável.
ENDERECO_ROBO = "robo-esp32.local"
PORTA_ROBO = 8765


class ESP32Wifi:
    def __init__(self):
        self.socket = None
        self.pendencia = bytearray()
        self._escrita = threading.Lock()
        self._ping = None
        self._prazo_ping = 0.0
        self.erro_ping = None

    def conectar(self, endereco):
        self.desconectar()
        self.socket = self._abrir_conexao(endereco, timeout=3)

    @staticmethod
    def _abrir_conexao(endereco, timeout):
        conexao = socket.create_connection((endereco, PORTA_ROBO), timeout=timeout)
        try:
            conexao.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conexao.settimeout(0.5)
        except OSError:
            conexao.close()
            raise
        return conexao

    def conectar_automaticamente(self):
        """Encontra a porta do robô na mesma rede Wi-Fi quando mDNS não existe."""
        self.desconectar()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rota:
            # Não envia pacote: serve apenas para descobrir a interface usada na Internet.
            rota.connect(("1.1.1.1", 80))
            ip_local = rota.getsockname()[0]
        octetos = ip_local.split(".")
        if len(octetos) != 4:
            raise ConnectionError("Não foi possível identificar a rede Wi-Fi atual.")
        prefixo = ".".join(octetos[:3])

        def testar(host):
            try:
                return host, self._abrir_conexao(host, timeout=0.25)
            except OSError:
                return host, None

        with ThreadPoolExecutor(max_workers=32) as executor:
            tarefas = [executor.submit(testar, f"{prefixo}.{final}") for final in range(2, 255)]
            for tarefa in as_completed(tarefas):
                host, conexao = tarefa.result()
                if conexao is not None:
                    for pendente in tarefas:
                        pendente.cancel()
                    self.socket = conexao
                    return host
        raise ConnectionError(f"Não encontrei o ESP32 na rede {prefixo}.0/24, porta {PORTA_ROBO}.")

    def conectado(self):
        return self.socket is not None

    def enviar(self, comando, **parametros):
        linha = json.dumps({"comando": comando, **parametros}) + "\n"
        with self._escrita:
            if not self.conectado():
                raise ConnectionError("ESP32 não conectado.")
            self.socket.sendall(linha.encode("utf-8"))

    def manter_ensaio(self, sessao_ativa=None):
        self._prazo_ping = time.monotonic() + 1.5
        if self._ping is None:
            parar = threading.Event()
            self._ping = parar
            threading.Thread(
                target=self._enviar_ping, args=(parar, sessao_ativa), daemon=True
            ).start()

    def interromper_ping(self):
        if self._ping is not None:
            self._ping.set()
            self._ping = None
        self.erro_ping = None

    def _enviar_ping(self, parar, sessao_ativa):
        while not parar.is_set():
            ativa = sessao_ativa() if sessao_ativa is not None else time.monotonic() < self._prazo_ping
            if not ativa:
                if not parar.is_set():
                    self.erro_ping = TimeoutError("A sessão do supervisório foi interrompida durante o ensaio.")
                return
            try:
                with self._escrita:
                    if parar.is_set() or not self.conectado():
                        return
                    self.socket.sendall(b'{"comando":"PING"}\n')
            except TimeoutError:
                # Um atraso isolado não encerra o ensaio.
                pass
            except OSError as erro:
                if not parar.is_set():
                    self.erro_ping = erro
                return
            parar.wait(0.3)

    def receber(self):
        if not select.select([self.socket], [], [], 0)[0]:
            return
        dados = self.socket.recv(8192)
        if not dados:
            raise ConnectionError("O ESP32 encerrou a conexão Wi-Fi.")
        self.pendencia.extend(dados)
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
            conexao = self.socket
            self.socket = None
            self.pendencia.clear()
            if conexao is not None:
                conexao.close()
