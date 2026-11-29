from pathlib import Path
from datetime import datetime

import pandas as pd


COLUNAS = [
    "tempo_s",
    "referencia_m",
    "posicao_m",
    "erro_m",
    "pwm_esquerdo",
    "pwm_direito",
    "vel_esq_cm_s",
    "vel_dir_cm_s",
    "vel_ref_cm_s",
    "controlador",
    "kp",
    "ki",
    "kd",
    "erro_direcao_pulsos",
    "ajuste_direcao_ms",
]


def criar_dataframe():
    return pd.DataFrame(columns=COLUNAS)


def adicionar_amostra(df, dados, configuracao):
    linha = {
        "tempo_s": dados.get("tempo_s", 0),
        "referencia_m": dados.get("referencia_m", configuracao["referencia"]),
        "posicao_m": dados.get("posicao_m", 0),
        "erro_m": dados.get("erro_m", 0),
        "pwm_esquerdo": dados.get("pwm_esquerdo", 0),
        "pwm_direito": dados.get("pwm_direito", 0),
        "vel_esq_cm_s": dados.get("vel_esq_cm_s"),
        "vel_dir_cm_s": dados.get("vel_dir_cm_s"),
        "vel_ref_cm_s": dados.get("vel_ref_cm_s"),
        "controlador": configuracao["controlador"],
        "kp": configuracao["kp"],
        "ki": configuracao["ki"],
        "kd": configuracao["kd"],
        "erro_direcao_pulsos": dados.get("erro_direcao_pulsos"),
        "ajuste_direcao_ms": dados.get("ajuste_direcao_ms"),
    }

    return pd.concat(
        [df, pd.DataFrame([linha])],
        ignore_index=True
    )


def salvar_experimento(df, controlador):
    pasta = Path(__file__).resolve().parent.parent / "dados" / "experimentos"
    pasta.mkdir(parents=True, exist_ok=True)

    horario = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

    arquivo = pasta / f"{horario}_{controlador}.csv"

    df.to_csv(arquivo, index=False)

    return arquivo
