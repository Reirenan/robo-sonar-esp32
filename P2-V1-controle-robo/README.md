# Controle de posição (P2-V1)

O robô se chama **Robô de Tesseu**.

O ESP32 controla os motores e conta os pulsos dos encoders. O supervisório em Streamlit conecta ao robô por Wi-Fi, inicia e para os ensaios e exibe os dados.

## Equipe

- Renan de Jesus Montenegro da Silva
- Ryan Carlos Silva Reis
- Alice Fernanda Borges Chaves
- Silas Henrique de Matos Cerqueira
- Wallace Max Correia da Silva
- Wesley Ithalo Santos Coelho

## 1. Baixar o projeto

No GitHub, selecione a branch `P2-V1-controle-robo`, baixe o ZIP e extraia. Abra a pasta `P2-V1-controle-robo` que contém `ihm/` e `esp32/`.

## 2. Preparar e gravar o ESP32

1. No Arduino IDE, instale o pacote de placas **esp32 da Espressif Systems**, versão 3.x, e a biblioteca **ArduinoJson**.
2. Na pasta `esp32/controle_robo/`, copie `wifi_config.example.h` para `wifi_config.h`. Preencha `REDE_WIFI` e `SENHA_WIFI` com os dados da rede local. Esse arquivo fica no computador.
3. Abra `esp32/controle_robo/controle_robo.ino`, conecte a placa com um cabo USB de dados e selecione o modelo da placa e a porta em **Ferramentas**. Para um ESP32 genérico compatível, selecione **ESP32 Dev Module**.
4. Clique em **Carregar**. Depois, abra o **Monitor Serial**, selecione **115200 baud** e reinicie a placa para ver o endereço IP exibido.

## 3. Rodar o supervisório no Windows

Com **Python 3.12** instalado, abra o PowerShell na pasta que contém `ihm/` e execute.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r ihm/requirements.txt
.\.venv\Scripts\python.exe -m streamlit run ihm/app.py --server.address 127.0.0.1 --server.port 8507
```

Deixe o terminal aberto. Acesse [http://127.0.0.1:8507](http://127.0.0.1:8507) no mesmo computador. Para rodar novamente depois, basta repetir o último comando.

## 4. Conectar e fazer um ensaio

1. Conecte o computador à mesma rede Wi-Fi configurada no ESP32.
2. No painel **ESP32 via Wi-Fi**, use `robo-esp32.local` ou informe o IP exibido no Monitor Serial. Clique em **Conectar ESP32** e aguarde o estado **Pronto**.
3. Com espaço livre para o robô, selecione o modo de controle e os valores de PWM. Em **Malha Aberta**, o ensaio dura **6 segundos** e o supervisório mostra os pulsos dos dois encoders. Em **PID**, selecione o encoder que mede a posição e defina a distância de referência.
4. Clique em **Iniciar**. Use **Parar** para interromper. Ao final, você pode baixar os dados em CSV.

## Problemas comuns

- **A página não abre** — confira se o Streamlit continua rodando no terminal e se o endereço está na porta `8507`.
- **O ESP32 não conecta** — confira se o PC está na mesma rede do robô e tente o IP mostrado no Monitor Serial. A porta do firmware é `8765`.
- **A porta USB não aparece** — teste um cabo USB de dados e selecione novamente a porta no Arduino IDE.
- **Outra aba está com o controle** — use apenas uma aba ou clique em **Usar conexão nesta aba**. A troca interrompe um ensaio em andamento.
