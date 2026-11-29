import plotly.graph_objects as go


def grafico_calibracao_encoders(df, normalizar_direita):
    direita_bruta = df["pulsos_dir_total"]
    fig = go.Figure()
    fig.add_scatter(
        x=df["tempo_s"], y=df["pulsos_esq_total"],
        mode="lines+markers", name="Pulsos esquerda",
    )
    fig.add_scatter(
        x=df["tempo_s"], y=direita_bruta * 0.53 if normalizar_direita else direita_bruta,
        mode="lines+markers", name="Direita × 0,53" if normalizar_direita else "Pulsos direita",
        customdata=direita_bruta,
        hovertemplate=(
            "%{y:.1f} normalizados · %{customdata:d} brutos" if normalizar_direita else None
        ),
    )
    fig.update_layout(
        title="Pulsos acumulados × tempo", xaxis_title="Tempo (s)",
        yaxis_title="Pulsos (escala de comparação)" if normalizar_direita else "Pulsos",
        hovermode="x unified",
    )
    return fig


def grafico_posicao(df):
    fig = go.Figure()

    fig.add_scatter(
        x=df["tempo_s"],
        y=df["referencia_m"],
        mode="lines",
        name="Referência"
    )

    fig.add_scatter(
        x=df["tempo_s"],
        y=df["posicao_m"],
        mode="lines",
        name="Posição estimada"
    )

    fig.update_layout(
        title="Posição × Tempo",
        xaxis_title="Tempo (s)",
        yaxis_title="Posição (m)",
        hovermode="x unified"
    )

    return fig


def grafico_erro(df):
    fig = go.Figure()

    fig.add_scatter(
        x=df["tempo_s"],
        y=df["erro_m"],
        mode="lines",
        name="Erro"
    )

    fig.add_hline(y=0)

    fig.update_layout(
        title="Erro × Tempo",
        xaxis_title="Tempo (s)",
        yaxis_title="Erro de posição (m)"
    )

    return fig


def grafico_comandos(df):
    fig = go.Figure()

    fig.add_scatter(
        x=df["tempo_s"],
        y=df["pwm_esquerdo"],
        mode="lines",
        name="Roda esquerda"
    )

    fig.add_scatter(
        x=df["tempo_s"],
        y=df["pwm_direito"],
        mode="lines",
        name="Roda direita"
    )

    fig.update_layout(
        title="Comandos dos Motores × Tempo",
        xaxis_title="Tempo (s)",
        yaxis_title="PWM"
    )

    return fig

def grafico_velocidade(df):
    fig = go.Figure()
    for campo, nome in (
        ("vel_ref_cm_s", "Meta comum"),
        ("vel_esq_cm_s", "Roda esquerda"),
        ("vel_dir_cm_s", "Roda direita"),
    ):
        if campo in df and df[campo].notna().any():
            fig.add_scatter(x=df["tempo_s"], y=df[campo], mode="lines", name=nome)
    fig.update_layout(
        title="Velocidade das rodas × Tempo",
        xaxis_title="Tempo (s)",
        yaxis_title="Velocidade (cm/s)",
        hovermode="x unified",
    )
    return fig
