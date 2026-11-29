from math import pi
import sys
import time
from pathlib import Path
from threading import RLock

import streamlit as st
import pandas as pd
from streamlit.runtime import Runtime
from streamlit.runtime.scriptrunner import get_script_run_ctx

RAIZ = Path(__file__).resolve().parent.parent
if str(RAIZ) not in sys.path:
    sys.path.insert(0, str(RAIZ))

from ihm.graficos import (
    grafico_calibracao_encoders, grafico_comandos, grafico_erro, grafico_posicao,
    grafico_velocidade,
)
from ihm.registro import adicionar_amostra, criar_dataframe, salvar_experimento
from ihm.wifi_esp32 import ENDERECO_ROBO, ESP32Wifi

st.set_page_config(page_title="Controle de Posição - ESP32", page_icon="🤖", layout="wide")

@st.cache_resource
def conexao_wifi_do_servidor():
    return {"esp": ESP32Wifi(), "trava": RLock(), "sessao": None}


conexao = conexao_wifi_do_servidor()
estado = st.session_state
if "sessao_supervisorio" not in estado:
    estado.sessao_supervisorio = object()
    estado.sessao_registrada = False
    estado.dados = criar_dataframe()
    estado.configuracao = None
    estado.fase = "ocioso"
    estado.mensagem = "Aguardando conexão"
    estado.calibrado = False
    estado.pronto = False
    estado.proxima_consulta = 0.0
    estado.ultimo_arquivo = None
    estado.telemetria_aberta = pd.DataFrame()
    estado.marco_metro_pendente = False
    estado.status_final_pendente = False

esp = conexao["esp"]


def manter_conexao_do_ensaio():
    sessao_id = get_script_run_ctx().session_id
    runtime = Runtime.instance()
    # O sinal acompanha a sessão do navegador, mesmo durante a atualização dos gráficos.
    esp.manter_ensaio(lambda: runtime.is_active_session(sessao_id))


def encerrar(mensagem):
    esp.interromper_ping()
    estado.fase = "ocioso"
    estado.mensagem = mensagem
    if not estado.dados.empty:
        estado.ultimo_arquivo = salvar_experimento(
            estado.dados, estado.configuracao["controlador"]
        )


def e_malha_aberta_em_execucao():
    return (
        estado.fase in {"executando", "parando", "finalizando"}
        and estado.configuracao is not None
        and estado.configuracao.get("controlador") == "Malha Aberta"
    )


def registrar_leitura_aberta(pulsos, instante):
    """Registra apenas os contadores reais; a distância não entra neste cálculo."""
    if not e_malha_aberta_em_execucao():
        return

    historico = estado.telemetria_aberta
    inicio = estado.get("inicio_malha_aberta", instante)
    anterior = historico.iloc[-1] if not historico.empty else None
    total_esq, total_dir = pulsos
    anterior_esq = int(anterior["pulsos_esq_total"]) if anterior is not None else 0
    anterior_dir = int(anterior["pulsos_dir_total"]) if anterior is not None else 0
    tempo_anterior = float(anterior["tempo_s"]) if anterior is not None else 0.0
    tempo_s = max(instante - inicio, 0.0)
    intervalo_s = max(tempo_s - tempo_anterior, 0.001)
    delta_esq = total_esq - anterior_esq
    delta_dir = total_dir - anterior_dir
    # Se o ESP reiniciar os contadores durante o ensaio, não apresenta RPM negativa.
    if delta_esq < 0 or delta_dir < 0:
        estado.telemetria_aberta = pd.DataFrame()
        estado.inicio_malha_aberta = instante
        registrar_leitura_aberta(pulsos, instante)
        return

    config = estado.configuracao
    ppv_esq = max(float(config["pulsos_esquerdo_por_volta"]), 1.0)
    ppv_dir = max(float(config["pulsos_direito_por_volta"]), 1.0)
    linha = {
        "tempo_s": tempo_s,
        "pulsos_esq_total": total_esq,
        "pulsos_dir_total": total_dir,
        "pulsos_esq_intervalo": delta_esq,
        "pulsos_dir_intervalo": delta_dir,
        "intervalo_s": intervalo_s,
        "rpm_esq": delta_esq * 60.0 / (ppv_esq * intervalo_s),
        "rpm_dir": delta_dir * 60.0 / (ppv_dir * intervalo_s),
        "marco_1m": estado.marco_metro_pendente,
    }
    estado.telemetria_aberta = pd.concat(
        [historico, pd.DataFrame([linha])], ignore_index=True
    )
    estado.marco_metro_pendente = False


def desconectar(mensagem):
    esp.interromper_ping()
    if esp.conectado() and estado.fase != "ocioso":
        try:
            esp.enviar("PARAR")
        except OSError:
            pass
    try:
        esp.desconectar()
    except OSError:
        pass
    estado.pronto = False
    estado.suporta_teste_encoders = False
    estado.calibrado = False
    estado.pulsos_encoders = None
    estado.base_encoders = (0, 0)
    if estado.fase in {"executando", "parando"}:
        encerrar(mensagem)
    else:
        estado.fase = "ocioso"
        estado.mensagem = mensagem


def conectar(endereco):
    try:
        try:
            esp.conectar(endereco)
        except OSError:
            # Hotspots de celular frequentemente não anunciam nomes .local para o Windows.
            # Nesse caso busca somente a porta do robô na própria faixa Wi-Fi.
            if endereco.lower() != ENDERECO_ROBO:
                raise
            endereco = esp.conectar_automaticamente()
        estado.ultima_resposta = time.monotonic()
        estado.proxima_consulta = 0.0
        estado.mensagem = f"Conectado a {endereco}. Aguardando resposta do ESP32"
    except OSError as erro:
        estado.mensagem = f"Falha ao conectar a {endereco}. Confira se o PC e o robô estão na rede Renan. {erro}"


def atualizar():
    agora = time.monotonic()
    if "ultima_resposta" not in estado:
        estado.ultima_resposta = agora
    for retorno in esp.receber():
        tipo = retorno.get("tipo")
        if tipo in {"STATUS", "INICIADO", "FIM", "ERRO", "TELEMETRIA"}:
            estado.ultima_resposta = agora
        if tipo == "TELEMETRIA":
            if estado.fase in {"executando", "parando"} and estado.configuracao["controlador"] != "Teste de encoders":
                estado.dados = adicionar_amostra(estado.dados, retorno, estado.configuracao)
            continue

        estado.calibrado = retorno.get("calibrado", estado.calibrado)
        mensagem = retorno.get("mensagem", tipo)
        if tipo != "STATUS" or mensagem not in {"Pronto", "Executando"} or not estado.pronto:
            estado.mensagem = mensagem
        if tipo == "STATUS":
            estado.pronto = mensagem != "Executando"
            estado.suporta_teste_encoders = retorno.get("teste_encoders_6s", False)
            pulsos = (retorno.get("pulsos_esquerdo"), retorno.get("pulsos_direito"))
            if all(isinstance(valor, int) and valor >= 0 for valor in pulsos):
                anteriores = estado.get("pulsos_encoders")
                if anteriores is not None and any(atual < anterior for atual, anterior in zip(pulsos, anteriores)):
                    estado.base_encoders = (0, 0)
                estado.pulsos_encoders = pulsos
                registrar_leitura_aberta(pulsos, agora)
            if estado.fase == "finalizando" and estado.status_final_pendente:
                estado.status_final_pendente = False
                encerrar(estado.mensagem)
        elif tipo == "INICIADO" and estado.fase == "iniciando":
            estado.dados = criar_dataframe()
            estado.ultimo_arquivo = None
            estado.configuracao = estado.configuracao_pendente
            estado.ultima_resposta = agora
            estado.pulsos_encoders = None
            estado.base_encoders = (0, 0)
            estado.inicio_malha_aberta = agora
            estado.telemetria_aberta = pd.DataFrame()
            estado.proxima_consulta = agora
            estado.fase = "executando"
        elif tipo == "FIM" and estado.fase in {"executando", "parando"}:
            esp.interromper_ping()
            if estado.configuracao["controlador"] == "Teste de encoders":
                estado.resultado_teste_encoders = retorno
            if estado.configuracao["controlador"] == "Malha Aberta":
                # Pede uma última leitura já com o motor parado, sem depender da odometria.
                estado.fase = "finalizando"
                estado.status_final_pendente = True
                estado.prazo_status_final = agora + 2
                esp.enviar("STATUS")
            else:
                encerrar(estado.mensagem)
        elif tipo == "ERRO" and estado.fase == "iniciando":
            esp.interromper_ping()
            estado.fase = "ocioso"

    if estado.fase == "iniciando" and agora >= estado.prazo:
        desconectar("Sem confirmação de início em 3 s. A conexão foi encerrada por segurança.")
    elif estado.fase in {"executando", "parando"}:
        if agora - estado.ultima_resposta >= 4:
            desconectar("Sem telemetria do ESP32 por 4 s. A conexão foi encerrada por segurança.")
        elif estado.fase == "executando":
            if esp.erro_ping is not None:
                desconectar(f"Falha no Wi-Fi durante o ensaio: {esp.erro_ping}")
            else:
                if agora >= estado.proxima_consulta:
                    estado.proxima_consulta = agora + 1
                    try:
                        esp.enviar("STATUS")
                    except TimeoutError:
                        estado.mensagem = "A leitura de pulsos atrasou; tentando novamente no próximo segundo."
    elif estado.fase == "finalizando":
        if agora >= estado.prazo_status_final:
            estado.status_final_pendente = False
            encerrar("Ensaio finalizado; a última leitura de pulsos não respondeu a tempo.")
    elif agora - estado.ultima_resposta >= 6:
        desconectar("Sem resposta do ESP32 por 6 s. A conexão foi encerrada para permitir reconectar.")
    elif agora >= estado.proxima_consulta:
        # Em malha aberta a série de calibração é deliberadamente amostrada a cada 1 s.
        estado.proxima_consulta = agora + (1 if e_malha_aberta_em_execucao() else 2)
        try:
            esp.enviar("STATUS")
        except TimeoutError:
            estado.mensagem = "A consulta STATUS demorou a sair. O supervisório vai consultar novamente."


@st.fragment(run_every=0.5)
def supervisorio():
    with conexao["trava"]:
        assumir_controle = not estado.sessao_registrada
        if not assumir_controle and conexao["sessao"] is not estado.sessao_supervisorio:
            st.info("Outra aba está com o controle do ESP32.")
            assumir_controle = st.button(
                "Usar conexão nesta aba",
                help="Assumir o controle encerra um ensaio em andamento por segurança.",
            )
            if not assumir_controle:
                return
        if assumir_controle:
            estado.sessao_registrada = True
            conexao["sessao"] = estado.sessao_supervisorio
            estado.fase = "ocioso"
            estado.pronto = False
            if esp.conectado():
                esp.interromper_ping()
                try:
                    esp.enviar("PARAR")
                except OSError:
                    # Sem PING, o firmware também encerra um ensaio pendente.
                    pass
                estado.ultima_resposta = time.monotonic()
                estado.proxima_consulta = 0.0
                estado.mensagem = "Conexão mantida. Consultando o ESP32."
        renderizar_supervisorio()


def renderizar_supervisorio():
    with st.sidebar:
        st.header("ESP32 via Wi-Fi")
        if esp.conectado():
            st.write(f"ESP32 em {esp.socket.getpeername()[0]}")
            if st.button("Desconectar"):
                desconectar("Desconectado")
        else:
            st.info("Conecte o computador ao ponto de acesso Renan do celular.")
            endereco = st.text_input(
                "Endereço do ESP32", value=ENDERECO_ROBO,
                help="Use robo-esp32.local. O ESP recebe o IP automaticamente do hotspot Renan.",
            ).strip()
            if st.button("Conectar ESP32", disabled=not endereco):
                conectar(endereco)

    if esp.conectado():
        try:
            atualizar()
        except OSError as erro:
            desconectar(f"Erro de leitura ou envio periódico no Wi-Fi: {erro}")

    st.title("Controle de Posição do Robô Móvel")
    st.write(f"**Estado:** {estado.mensagem}")
    ocupado = estado.fase != "ocioso"
    disponivel = esp.conectado() and estado.pronto and not ocupado
    st.caption("Odometria configurada" if estado.calibrado else "Configure a odometria antes do ensaio")
    with st.expander("Teste dos encoders por Wi-Fi"):
        pulsos = estado.get("pulsos_encoders")
        if ocupado:
            st.info("Pare o ensaio antes de girar as rodas à mão.")
        elif not esp.conectado():
            st.info("Conecte o Robo-ESP32 por Wi-Fi para ler os encoders.")
        elif pulsos is None:
            st.info("Aguardando os contadores. A leitura requer o firmware com teste dos encoders por Wi-Fi.")
        else:
            st.caption("Gire uma roda por vez. Uma volta do disco de 20 furos deve somar cerca de 20 pulsos.")
            if st.button("Zerar leitura do teste"):
                estado.base_encoders = pulsos
            base = estado.get("base_encoders", (0, 0))
            esquerda, direita = st.columns(2)
            esquerda.metric("Pulsos da esquerda", pulsos[0] - base[0])
            direita.metric("Pulsos da direita", pulsos[1] - base[1])
    with st.expander("Configuração da odometria", expanded=not estado.calibrado):
        diametro = st.number_input("Diâmetro da roda (mm)", min_value=1.0, max_value=1000.0, value=65.0)
        pulsos_esq = st.number_input(
            "Pulsos por volta do pneu esquerdo", min_value=1.0, max_value=100000.0,
            value=(901 / 1.51) * pi * 0.065,
        )
        pulsos_dir = st.number_input(
            "Pulsos por volta do pneu direito", min_value=1.0, max_value=100000.0,
            value=1335 * pi * 0.065,
        )
        salvar_odometria = st.button(
            "Salvar odometria", disabled=not disponivel
        )
    col1, col2 = st.columns(2)
    with col1:
        controlador = st.selectbox(
            "Modo de controle", ["Malha Aberta", "P", "I", "D", "PI", "PD", "PID"],
            disabled=ocupado,
        )
        referencia = st.slider("Referência de posição (m)", 0.0, 1.0, 1.0, 0.01, disabled=ocupado)
        encoder_posicao = st.selectbox(
            "Encoder para medir a posição", ("Esquerdo", "Direito"),
            disabled=ocupado or controlador == "Malha Aberta",
        )
    with col2:
        kp = st.slider("Kp", 0.0, 20.0, 6.0, 0.1, disabled=ocupado)
        ki = st.slider("Ki", 0.0, 20.0, 2.0, 0.1, disabled=ocupado)
        kd = st.slider("Kd", 0.0, 20.0, 0.6, 0.1, disabled=ocupado)

    st.subheader("Ajuste dos motores")
    esquerdo, direito = st.columns(2)
    pwm_base_esquerdo = esquerdo.number_input("PWM base esquerdo", 0, 255, 175, disabled=ocupado)
    pwm_base_direito = direito.number_input("PWM base direito", 0, 255, 180, disabled=ocupado)
    if controlador == "Malha Aberta":
        st.caption("Malha aberta: 6 s com os PWMs base. A referência de posição serve para comparar no gráfico. Os pulsos são registrados a cada 1 s.")
    else:
        st.caption("A posição e a parada usam o encoder selecionado. Cada motor usa seu PWM base enquanto ligado.")

    with st.expander("Teste de encoders com motores por 6 s"):
        st.caption("Coloque o robô no chão, com espaço livre para 6 s de movimento. Se for calibrar, use uma marca em cada pneu e conte as voltas reais.")
        suporta_teste = estado.get("suporta_teste_encoders", False)
        if disponivel and not suporta_teste:
            st.info("Grave o firmware atualizado para habilitar o teste.")
        teste_disponivel = disponivel and suporta_teste and pwm_base_esquerdo > 0 and pwm_base_direito > 0
        testar_encoders = st.button("Iniciar teste de 6 s", disabled=not teste_disponivel)
        teste = estado.get("resultado_teste_encoders")
        if teste and "pulsos_teste_esquerdo" in teste:
            st.write(f"Duração: {teste['duracao_teste_ms'] / 1000:.3f} s")
            lado_esq, lado_dir = st.columns(2)
            for coluna, lado in ((lado_esq, "esquerdo"), (lado_dir, "direito")):
                total = teste[f"pulsos_teste_{lado}"]
                coluna.metric(f"Pulsos do lado {lado}", total)
                if teste.get("teste_completo"):
                    voltas = coluna.number_input(
                        f"Voltas reais do pneu {lado}", min_value=0.01, value=None, step=0.1,
                    )
                    if voltas is not None:
                        coluna.write(f"{total / voltas:.1f} pulsos por volta")
            if not teste.get("teste_completo"):
                st.warning("Teste interrompido. Os contadores são parciais.")


    col_inicio, col_parada, col_reinicio = st.columns(3)
    iniciar = col_inicio.button(
        "Iniciar", type="primary", disabled=not (disponivel and estado.calibrado)
    )
    parar = col_parada.button("Parar", disabled=estado.fase != "executando")
    reiniciar = col_reinicio.button("Reiniciar", disabled=not disponivel)
    if estado.fase == "executando" and estado.configuracao and estado.configuracao.get("controlador") == "Malha Aberta":
        if st.button("Marcar leitura na posição de 1 m"):
            estado.marco_metro_pendente = True
            try:
                esp.enviar("STATUS")
                estado.mensagem = "Marca de 1 m solicitada: será registrada na próxima resposta do ESP32."
            except OSError as erro:
                desconectar(f"Não foi possível marcar a leitura de 1 m: {erro}")
    comando = None
    try:
        if salvar_odometria:
            comando = "CONFIGURAR_ODOMETRIA"
            esp.enviar(
                comando, diametro_mm=diametro,
                pulsos_esquerdo_por_volta=pulsos_esq, pulsos_direito_por_volta=pulsos_dir,
            )
        if testar_encoders:
            comando = "TESTAR_ENCODERS"
            estado.resultado_teste_encoders = None
            estado.configuracao_pendente = {"controlador": "Teste de encoders"}
            esp.enviar(comando, pwm_base_esquerdo=pwm_base_esquerdo, pwm_base_direito=pwm_base_direito)
            estado.fase = "iniciando"
            estado.prazo = time.monotonic() + 3
            estado.mensagem = "Aguardando confirmação do teste de encoders"
            manter_conexao_do_ensaio()
        if iniciar:
            comando = "INICIAR"
            estado.configuracao_pendente = dict(
                controlador=controlador, referencia=referencia, kp=kp, ki=ki, kd=kd,
                pwm_base_esquerdo=pwm_base_esquerdo, pwm_base_direito=pwm_base_direito,
                pulsos_esquerdo_por_volta=pulsos_esq, pulsos_direito_por_volta=pulsos_dir,
            )
            esp.enviar(
                "INICIAR",
                controlador="ABERTA" if controlador == "Malha Aberta" else controlador,
                referencia=referencia, kp=kp, ki=ki, kd=kd,
                pwm_base_esquerdo=pwm_base_esquerdo, pwm_base_direito=pwm_base_direito,
                encoder_posicao="D" if encoder_posicao == "Direito" else "E",
            )
            estado.fase = "iniciando"
            estado.telemetria_aberta = pd.DataFrame()
            estado.marco_metro_pendente = False
            estado.prazo = time.monotonic() + 3
            estado.mensagem = "Aguardando confirmação de início"
            manter_conexao_do_ensaio()
        if parar:
            comando = "PARAR"
            esp.interromper_ping()
            esp.enviar("PARAR")
            estado.fase = "parando"
            estado.mensagem = "Aguardando confirmação de parada"
        if reiniciar:
            comando = "REINICIAR"
            esp.enviar("REINICIAR")
            estado.dados = criar_dataframe()
            estado.ultimo_arquivo = None
    except TimeoutError:
        if comando in {"INICIAR", "PARAR", "TESTAR_ENCODERS"}:
            if comando in {"INICIAR", "TESTAR_ENCODERS"}:
                estado.fase = "iniciando"
            desconectar(f"Tempo esgotado ao enviar {comando}. A conexão foi encerrada por segurança.")
        else:
            estado.mensagem = f"Tempo esgotado ao enviar {comando}. Aguarde a resposta antes de repetir."
    except OSError as erro:
        desconectar(f"Erro do Windows ao enviar {comando}: {erro}")

    df = estado.dados
    telemetria_aberta = estado.telemetria_aberta
    if not telemetria_aberta.empty:
        st.subheader("Calibração da malha aberta — contadores brutos")
        ultima_aberta = telemetria_aberta.iloc[-1]
        esq, dir, rpm_esq, rpm_dir = st.columns(4)
        esq.metric("Pulsos totais — esquerda", int(ultima_aberta["pulsos_esq_total"]))
        dir.metric("Pulsos totais — direita", int(ultima_aberta["pulsos_dir_total"]))
        rpm_esq.metric("RPM estimado — esquerda", f"{ultima_aberta['rpm_esq']:.1f}")
        rpm_dir.metric("RPM estimado — direita", f"{ultima_aberta['rpm_dir']:.1f}")
        st.caption("RPM calculado pelo delta de pulsos entre leituras e pelos pulsos por volta informados acima. Os totais são a referência para calibrar 1 m.")
        if telemetria_aberta["marco_1m"].any():
            marca = telemetria_aberta[telemetria_aberta["marco_1m"]].iloc[-1]
            st.success(
                f"Marca de 1 m: esquerda {int(marca['pulsos_esq_total'])} pulsos · "
                f"direita {int(marca['pulsos_dir_total'])} pulsos."
            )
        normalizar_direita = st.checkbox("Normalizar a linha direita (× 0,53)", value=True)
        st.plotly_chart(
            grafico_calibracao_encoders(telemetria_aberta, normalizar_direita),
            width="stretch",
        )
        st.dataframe(telemetria_aberta, width="stretch")
        st.download_button(
            "Baixar calibração da malha aberta (.csv)",
            telemetria_aberta.to_csv(index=False).encode("utf-8"),
            file_name="calibracao_malha_aberta.csv", mime="text/csv",
        )
    st.subheader("Monitoramento")
    if df.empty:
        st.info("Os gráficos aparecem quando o ESP32 envia amostras.")
        return

    ultima = df.iloc[-1]
    for coluna, rotulo, campo in zip(
        st.columns(3), ("Referência", "Posição estimada", "Erro"),
        ("referencia_m", "posicao_m", "erro_m"),
    ):
        coluna.metric(rotulo, f"{ultima[campo]:.3f} m")
    st.caption(f"Controlador: {ultima['controlador']} · PWM esquerdo: {ultima['pwm_esquerdo']:.0f} · PWM direito: {ultima['pwm_direito']:.0f}")
    config = estado.configuracao
    if "pwm_base_esquerdo" in config:
        st.subheader("Ajuste de PWM medido")
        amostras_ativas = df[(df["pwm_esquerdo"] > 0) | (df["pwm_direito"] > 0)]
        if amostras_ativas.empty:
            st.caption("Aguardando uma amostra com os motores acionados.")
        else:
            esquerda, direita = st.columns(2)
            ativa = amostras_ativas.iloc[-1]
            for coluna, lado in ((esquerda, "esquerdo"), (direita, "direito")):
                base = config[f"pwm_base_{lado}"]
                aplicado = int(ativa[f"pwm_{lado}"])
                coluna.metric(f"PWM {lado} na última amostra ativa", aplicado)
                coluna.caption(f"Base: {base} · Ajuste: {aplicado - base:+d}")
    st.progress(min(max(float(ultima["posicao_m"]), 0.0), 1.0))
    posicao, erro, motores, dados = st.tabs(["Posição", "Erro", "Motores", "Dados"])
    posicao.plotly_chart(grafico_posicao(df), width="stretch")
    erro.plotly_chart(grafico_erro(df), width="stretch")
    if "vel_esq_cm_s" in df and df["vel_esq_cm_s"].notna().any():
        motores.plotly_chart(grafico_velocidade(df), width="stretch")
    motores.plotly_chart(grafico_comandos(df), width="stretch")
    dados.dataframe(df, width="stretch")
    st.download_button(
        "Baixar dados do experimento (.csv)", df.to_csv(index=False).encode("utf-8"),
        file_name="experimento_robo.csv", mime="text/csv",
    )
    if estado.ultimo_arquivo:
        st.success(f"Experimento salvo em {estado.ultimo_arquivo}")


supervisorio()
