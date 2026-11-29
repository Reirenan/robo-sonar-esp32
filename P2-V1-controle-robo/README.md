# P2-V1 — Controle de posição do robô

- `ihm/` contém o supervisório em Python com Streamlit.
- `esp32/controle_robo/` contém o firmware Arduino do ESP32.

## Firmware

Copie `wifi_config.example.h` para `wifi_config.h` na pasta do sketch e preencha o nome e a senha da rede local. Abra `controle_robo.ino` no Arduino IDE e use o pacote de placas ESP32 e a biblioteca ArduinoJson.

## Supervisório

Com o PC e o ESP32 na mesma rede Wi-Fi, execute estes comandos na pasta `P2-V1-controle-robo`.

```powershell
python -m pip install -r ihm/requirements.txt
python -m streamlit run ihm/app.py --server.address 127.0.0.1 --server.port 8507
```

Abra `http://127.0.0.1:8507` e conecte ao ESP32 pelo nome `robo-esp32.local` ou pelo IP que aparece na saída serial da placa.
