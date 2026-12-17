# OpenExo — ramo FSR-free (coleta de dados + controle sem FSR)

Base: OpenExo `main`, commit `523852a` (2026-06-11).

## Estado

- **Usado no hardware:** coleta de dados com dois participantes, em torque zero, em piso plano, escada e curvas. Placas: Teensy 4.1 e Nano 33 BLE Rev2.
- **Não testado:** assistência comandada pelos estimadores (`fcNoFSR`) com uma pessoa. Nas coletas, os estimadores só rodaram e foram gravados.
- **Testado só no PC:** a recuperação do travamento do estimador, descrita abaixo. Gravar as placas e conferir na bancada antes de usar com torque.

## O que faz

| Placa | O que mudou |
|---|---|
| Nano 33 BLE | Lê a IMU da placa (acelerômetro + giroscópio) a 200 Hz e manda à Teensy pelo UART já existente (mensagem compacta `0x21`). |
| Teensy 4.1 | Filtro complementar → inclinação da pelve. Dois estimadores de fase (retrato de fase, Choi 2023) rodando sempre: só encoder e encoder + IMU. Gravação de tudo no cartão SD, um registro por volta do laço (~430 Hz medidos nas coletas, com ~2% dos registros perdidos). Opção de usar o estimador no lugar do FSR. |

Grava, por lado: FSR (calcanhar, dedo, eventos, % marcha), posição/velocidade/corrente do motor, comando de torque, leitura de torque, bytes brutos 6 e 7 da resposta CAN, saídas dos dois estimadores, flag de proteção e tempo de execução do estimador. Globais: IMU bruta, inclinação da pelve, idade do último pacote da IMU, estado do exo, LED de sincronismo.

## Escolher o modo pelo app (sem regravar)

Controlador de quadril novo: **`fcNoFSR`**. É o Franks–Collins original, com os mesmos 15 parâmetros, mais um 16º, **`phase_src`**: 1 = só encoder; 2 = encoder + IMU (C2).
- C1: escolha `franksCollinsHip` no app (fase pelos FSRs).
- C2: escolha `fcNoFSR` no app (fase pelo estimador).
- Copie `SDCard/hipControllers/fcNoFSR.csv` para a pasta `hipControllers/` do cartão. Sem esse arquivo, o controlador não aparece no app.
- Para ele ser o padrão ao ligar: `hipDefaultController = fcNoFSR` no `config.ini`.
- Os dois estimadores e os FSRs são gravados no log com qualquer controlador; a coluna `phase_source` mostra qual fase estava em uso.

## Antes de gravar: conferir `ExoCode/src/FsrFreeConfig.h`

1. **`PHASE_SOURCE`** — deixe em `PHASE_SOURCE_FSR` (padrão). Só mude se quiser forçar o estimador em *todos* os controladores.
2. **`NANO33_IMU_BMI270`** — já vem ativado (Nano Rev2). Comente a linha se o Nano for o original (LSM9DS1).
3. **Sinais (CHECK)** — `HIP_FLEXION_SIGN_LEFT/RIGHT`: flexão positiva nos dois lados.
4. **Eixos do Nano na caixa** — `PELVIS_AXIS_*` e `PELVIS_SIGN_*`. Caixa na cintura, atrás: y para cima, x para a esquerda, z para trás. Versões anteriores tinham x e z trocados e mediam a inclinação no plano frontal: não usar `pelvis_tilt_deg` nem `pp_imu_*` dos logs delas. Para conferir: parado em pé, o eixo VERTICAL deve ler ≈ +1 g; inclinando o tronco para frente, `pelvis_tilt_deg` deve aumentar.
5. **`PP_PHASE_OFFSET_PCT`** (17 %, valor do Choi) e **`PP_TOE_OFF_PCT`** (60 %) — valores iniciais; identificar com os seus dados de C0/C1.

## Gravação

### O que instalar

| Para | O quê | Como |
|---|---|---|
| Teensy 4.1 | Arduino IDE 2 + **Teensyduino** (testado com o núcleo 1.62.0); já traz SD, SdFat (RingBuf), SPI, Wire, Servo, FlexCAN_T4 | Boards Manager ("Teensy") |
| Teensy 4.1 | Adafruit INA260 Library, Adafruit BusIO, Adafruit BNO055, Adafruit Unified Sensor | Library Manager, ou copiar `Libraries/` para `Documentos\Arduino\libraries` |
| Nano 33 BLE | Pacote **Arduino Mbed OS Nano Boards** (testado com 4.6.0) | Boards Manager |
| Nano 33 BLE | ArduinoBLE, Adafruit BNO055, Adafruit BusIO, Adafruit Unified Sensor | Library Manager, ou `Libraries/` |
| Nano 33 BLE **Rev2** (só se for Rev2) | **Arduino_BMI270_BMM150** (`NANO33_IMU_BMI270` já vem ativado em `FsrFreeConfig.h`) | Library Manager |
| GUI (Python 3) | PySide6, pyqtgraph, bleak | `pip install -r Python_GUI/GUI_requirements.txt` |

- Nano 33 BLE original (LSM9DS1): **nenhuma biblioteca de IMU**; a LSM9DS1 é lida diretamente em `PelvisImu.cpp`.
- `Arduino_LPS22HB` **não** é mais necessária: o `WaistBarometer` (não usado pelo ExoCode) fica desligado por padrão (`USE_WAIST_BAROMETER 0`).

1. Abra `ExoCode/ExoCode.ino`.
2. Placa **Arduino Nano 33 BLE** → Upload.
3. Placa **Teensy 4.1** → Upload.
4. Cartão SD na Teensy com o `config.ini` de sempre.

O mesmo sketch serve às duas placas, como no OpenExo original.

## Calibração parada (FSR e postura em pé)

Com `FSR_STATIC_CALIBRATION = 1` (padrão), a calibração dos FSRs é feita **com a pessoa parada em pé**, peso nos dois pés, e não mais andando.

1. Iniciar o trial no app. O "Start Trial" já manda a calibração dos FSRs.
2. **Ficar parado em pé por 5 s**, olhando para frente, sem mexer as pernas.
3. Pronto: não há mais a etapa de 7 passos de refinamento.

**Na GUI:** ao clicar em **Start Trial** ou **Recalibrate FSRs**, abre uma janela com contagem regressiva ("Fique parado em pé: 5 s"). No fim, a Teensy manda o resultado e a janela mostra:
- **Calibração OK**, com a variação do quadril de cada lado; ou
- **Calibração com problema — refaça**, dizendo o que falhou. Exemplos: "FSR dedo esquerdo: sem carga" ou "Quadril direito mexeu 3,1° (máx. 2°)".

Se o resultado não chegar em ~6 s, a janela mostra "Sem resposta da Teensy". Caminho do resultado: Teensy → UART 0x1F → Nano → BLE `u` → GUI.

O que o firmware faz nesses 5 s:
- **FSR:** guarda a média de cada sensor (nível "em pé"). A leitura calibrada fica ≈ 1 em pé, ≈ 0 com o pé no ar e > 1 no apoio simples. Sensor sem carga (abaixo do mínimo) é rejeitado: `fsr_cal_ok = 0` no log.
- **Quadril e pelve:** guarda a média do ângulo do quadril e da inclinação da pelve. Esse vira o zero do ângulo enviado à GUI e usado pelos estimadores (`pp_enc_in_deg`). Se o quadril variou mais de `STAND_MAX_STD_DEG` (2°), `stand_ok = 0`: a pessoa se mexeu, refazer.

Para voltar ao comportamento original (calibração andando), `FSR_STATIC_CALIBRATION = 0`.

**Por que mudou:** nos testes de 2026-12-01 a calibração foi feita parado, mas o código original espera a pessoa andando (mínimo e máximo em 5 s). Com mínimo ≈ máximo, a leitura calibrada explodia (valores de −13 a +327 na GUI) e o contato com o chão não era detectado.

## Leitura do motor AK60v3 (corrigida)

Os logs de 2026-12-01 mostram que a resposta CAN do AK60v3 vem no formato "servo" da CubeMars (campos int16 com sinal), e não no formato MIT que o código original decodificava. Indício: a corrente era sempre 0x0000 ou 0xFFFF (0 ou −0,01 A), lida como −10,3 A e +319 A. O ângulo saía com escala e deslocamento errados.

Com `AK60V3_SERVO_FEEDBACK = 1`: posição = int16 × 0,1°, velocidade = int16 × 10 eRPM, corrente = int16 × 0,01 A.

**Conferir na bancada:** girar a articulação 90° com um transferidor e comparar com `hip_abs_deg` no log. Se não bater, ajustar `AK60V3_POS_LSB_DEG` e conferir no manual do motor.

## Configuração dos motores AK60v3 (AK Config UI) e taxa

Base: CubeMars "V3 Drive Software User Manual" V1.0.1.

1. Conecte o R-Link (921600) e clique **Read** em Basic e em Advanced antes de mudar qualquer coisa; o manual avisa que gravar sem ler estraga os outros parâmetros. Não use a aba Firmware nem "Motor/Encoder Identification" com o motor montado.
2. Basic → Application Configuration:
   - CAN Mode: **Periodic Feedback**
   - CAN Bitrate: **1 Mbps** (o mesmo da Teensy)
   - CAN Fdb Rate: **1000 Hz** (era 50 Hz; com o laço da Teensy a ~430 Hz, toda volta recebe um quadro novo; barramento ~40–47% ocupado)
   - CAN ID: não mudar (65 esquerdo, 33 direito, como no guia OpenExo)
   - Advanced: não gravar. O guia OpenExo (AK60v1.1, CubeMarsTool V1.32) usa limite de corrente 13,5 A e FW 13 A; no V3 os campos são outros, só comparar após o Read.
   - Timeout: **0 / desligado** (guia OpenExo "Configuring the Motors": timeout diferente de 0 atrapalha o modo bilateral; se o campo não aceitar 0, deixar o valor lido)
   - **Write**, desligar e ligar, **Read** de novo para conferir.
3. Anote o "Pole Pairs" lido e corrija `AK60V3_POLE_PAIRS` (só afeta a velocidade gravada).

Firmware (seção 8 do `FsrFreeConfig.h`):
- lê o CAN também com motor desligado (`CAN_READ_WHEN_DISABLED`);
- ignora o quadro de partida 0x2C e a confirmação de desligamento 0x77;
- código de erro 1–7 em 5 quadros seguidos → desliga o torque do motor;
- comando de torque no campo do manual (N·m, ±12) (`AK60V3_MIT_TORQUE_FIELD`);
- I2C para o Nano a 400 kHz (`RT_I2C_CLOCK_HZ`) e envio de tempo real a 40 Hz (`Config.h`), para o laço parar de travar;
- log novo: `can_fn` (deve ser 41 = 0x29), `can_skipped`, `can_age_ms`.

## Teste de bancada sugerido (antes de pessoas)

1. Exo na mesa, torque zero, iniciar trial no app → deve aparecer `LOG000.BIN` no SD.
2. Mover a coxa à mão: `L_pp_enc_in_deg` aumenta na flexão? (senão inverta o sinal)
3. Inclinar a caixa para frente: `pelvis_tilt_deg` aumenta? `imu_ok = 1`? `imu_age_us` < 20 000?
4. `R_est_exec_us` e `loop_dt_us` (≈ 2300 µs em média nas coletas).
5. Na GUI, tela **Sensors**: o ângulo do quadril aumenta na flexão? Com torque comandado positivo, i·kt fica positivo e acompanha o Desired?
6. Parar o trial no app antes de desligar (fecha o arquivo).

## Logger no cartão SD: botões na GUI

Tela do trial, seção **SD Logger (Teensy)**:
- **Iniciar logger:** abre um novo `LOGnnn.BIN` na hora, com ou sem trial, com motores ligados ou desligados.
- **Encerrar logger:** fecha o arquivo. Se um trial estiver rodando, a gravação automática fica desligada até esse trial terminar.
- **Indicador:** "GRAVANDO LOG003.BIN — 12 MB", atualizado a cada 1 s pela Teensy. Mostra também amostras perdidas e erro de cartão.
- **Gravação automática:** com `DATALOG_AUTO_WITH_TRIAL = 1` (padrão), o logger também grava sozinho durante o trial, como antes. Com 0, só grava pelos botões.

Caminho dos comandos: GUI → BLE (`J` inicia, `K` encerra) → Nano → UART (0x1D) → Teensy. Status: Teensy → UART (0x1E) → Nano → BLE (`b`) → GUI.

## IMU da pelve a 200 Hz (Nano 33 BLE Rev2)

Testes em um Nano reserva: a leitura da biblioteca levava 10,7 ms por amostra e limitava o exo a ~48 Hz. Agora (`NANO_IMU_FAST 1`, seção do Nano no `FsrFreeConfig.h`):
- I2C interno a 400 kHz e uma leitura de 12 bytes (~0,5 ms);
- sensor a 200 Hz com filtro normal (corte 89 Hz acc / 77 Hz gyro; a biblioteca usava OSR2, metade);
- acelerômetro ±8 g; amostra em fundo de escala conta como saturada (`imu_saturated`), não como corrompida;
- só envia amostra nova (o relógio do sensor manda; sem repetir nem pular);
- mensagem compacta à Teensy (UART 0x21, 20 bytes com int16 crus, em vez de 8 floats); a Teensy converte;
- filtro da pelve com constante de tempo de 0,49 s (`PELVIS_CF_TAU_S`), igual ao comportamento anterior a 100 Hz.
- Ao ligar, o Nano escreve na serial USB os registradores lidos de volta ("Pelvis IMU: ... OK"); no log, `imu_cfg_ok` = 1.
- Para voltar ao modo antigo: `NANO_IMU_FAST 0` e gravar o Nano.

## Pausar a transmissão ao vivo (botão na GUI)

Na tela do trial, seção "SD Logger (Teensy)": botão **Transmissão ao vivo**.
- Desligado (botão vermelho): a Teensy para de enviar os dados de tempo real ao Nano (sem I2C no laço) e o Nano para de mandá-los por BLE. Os gráficos param; o logger no SD continua gravando tudo.
- Status e status do logger continuam chegando.
- Ao conectar, a GUI religa a transmissão (3 s depois). A Teensy liga a transmissão ao ser energizada.
- No log: campo `rt_stream_on` (1 ligado, 0 pausado).
- Comandos BLE: 'V' liga, 'Y' desliga; UART 0x20.

## Baixar os logs pelo cabo USB (sem tirar o cartão)

**Pela GUI:** botão **Baixar logs (USB)**. Precisa do cabo USB da Teensy ligado no PC, com o trial e o logger parados.
1. Escolher a porta. A Teensy aparece marcada como [Teensy].
2. Responder se quer apagar os arquivos do cartão depois de copiados.
3. Os arquivos vão para `Python_GUI/Saved_Data/sd_logs/`. Cada cópia é conferida por CRC-32, e arquivos já copiados são pulados.

Requer `pip install pyserial`, que já está no `GUI_requirements.txt`. A conexão BLE pode continuar aberta durante a cópia.

**Pela linha de comando:** `python tools/oex_sd_download.py COM5 --out dados` (opções `--list` e `--delete`).

**Velocidade:** limitada pelo cartão e pelo USB. Ainda não foi medida, mas deve ser bem menos de 1 min para um trial de 10 min (~110 MB). Durante a cópia, o laço de controle fica parado; por isso a Teensy recusa o comando com o trial rodando ou o logger aberto (`OEXERR stop_the_trial_first`).

**Pelo BLE (sem cabo):** não implementado. Ao ritmo medido do canal (~38 mensagens/s), seria ~1 kB/s: um trial de 1 min (~11 MB) levaria ~3 h.

## Ler os dados

```
python tools/oexlog_to_csv.py LOG000.BIN
```
Gera `LOG000.csv` (primeira linha = configuração usada na gravação).

## GUI (Python_GUI): telas novas

Botões novos no Active Trial, seção **Advanced**. As telas originais não mudaram.

| Botão | Tela | O que mostra |
|---|---|---|
| **Bio Feedback (4 FSRs)** | `pages/BioFeedback4FsrPage.py` | Um gráfico com Toe-left, Toe-right, Heel-left, Heel-right. Cada curva pode ser ocultada e ter o índice `data[n]` trocado na tela. Meta (alvo) aplicável a qualquer um dos quatro sinais, com bipe e contador. |
| **Sensors (FSR/Enc/Torque)** | `pages/SensorsPage.py` | Três gráficos com o tempo em comum: (1) os 4 FSRs; (2) ângulo do quadril esq./dir. [graus]; (3) torque comandado (linha cheia) e torque estimado pela corrente, i·kt (tracejado). Cada curva pode ser ocultada. |

**Bio Feedback (4 FSRs)**, com dados simulados:

![Tela Bio Feedback (4 FSRs)](Documentation/Figures/fsr_free/gui_biofeedback_4fsr.png)

**Sensors**, com dados simulados:

![Tela Sensors](Documentation/Figures/fsr_free/gui_sensors.png)

Taxa da GUI ≈ 30 Hz (BLE), só para acompanhar a coleta. Os dados para análise são os do SD (~430 Hz).

### Canais enviados à GUI em tempo real (quadril bilateral)

`get_real_time_data()` em `uart_commands.h`; nomes em `PlottingTitles.h` (chegam à GUI pelo handshake).

| idx | OpenExo original | Este ramo |
|---|---|---|
| 0 / 2 | Measured Torque (sensor de torque) D / E | **Motor Torque i·kt (D / E) [Nm]** = `motor.i * motor.kt * motor.gearing` |
| 1 / 3 | Desired Torque D / E | igual |
| 4 / 6 | Gait/100 D / E | **Hip Angle (D / E) [graus]** = `pp_enc_input_deg` (zero = postura em pé da calibração) |
| 5 / 7 | Toe FSR D / E | igual |
| 8 / 9 | Heel FSR D / E | igual |
| 10 | Bateria | igual |

- A % da marcha pelo FSR saiu da GUI, mas continua gravada no SD.
- i·kt inverte a conversão que o firmware usa para comandar o motor (`Joint.cpp`: setpoint / gearing; `Motor.cpp`: corrente = torque / kt). É o torque estimado no motor, não o torque na interface com a perna. Motor usado: AK60v3, kt = 0,185 × 6 Nm/A ("experimentally determined", incluindo a redução interna 6:1; `Motor.cpp`).
- Ao marcar um trial, `data[1]` (Desired R) recebe o número da marcação naquele pacote (comportamento do original): aparece como um pico isolado.
- As capturas de tela acima usam dados simulados.

## Contato do FSR com níveis aprendidos na caminhada

Com `FSR_ADAPTIVE_RANGE = 1` (padrão, `FsrAdaptiveRange.h`), cada FSR aprende os níveis com e sem carga durante a marcha, a partir da calibração parada. Isso evita que um calcanhar pré-carregado pareça sempre apoiado. São necessários cerca de 10 s de caminhada para os níveis se ajustarem. Parâmetros na seção 6b do `FsrFreeConfig.h`.

## Recuperação do travamento do estimador

O estimador só aceita um máximo de flexão acima do centro das passadas anteriores. Se o ângulo mudava para um nível mais baixo (após a calibração em pé ou com passos menores), nenhum máximo era mais aceito e a fase ficava inválida até reiniciar.

Agora, após `PP_MAX_STRIDE_MS` (2 s) sem um máximo aceito, o `PhasePortrait.h` descarta a normalização e a aprende de novo. A fase volta a ser válida depois de `PP_STRIDES_TO_VALID` passadas. Enquanto isso, no modo `fcNoFSR`, o torque do quadril fica em zero.

**Atenção:** antes, um estimador travado mantinha o torque em zero. Com a correção, a assistência volta sozinha quando a marcha é reconhecida de novo.

## Proteções (modo sem FSR)

Torque do quadril = 0 enquanto o estimador não for válido: menos de 2 passadas desde o início, amplitude < 5°, passada fora de 600–2000 ms, mais de 1,5 passada sem máximo de flexão, ou IMU sem dados há 50 ms (modo encoder + IMU).

## Pontos a conferir

- **Bytes 6 e 7 da resposta CAN** são gravados brutos (`can_b6`, `can_b7`). Em alguns firmwares AK são temperatura e código de erro; confirmar no manual do seu modelo CubeMars antes de interpretar.
- **O controlador Franks–Collins deste commit usa `percent_stance`** (via `_get_percent_gait`), não `percent_gait`, junto com `expected_step_duration`. No modo sem FSR, o estimador fornece os dois; a fase de apoio é aproximada por `PP_TOE_OFF_PCT`.
- Ao parar de andar, a assistência só é zerada depois de ~1,5 passada sem novo máximo de flexão.
- `SD.begin()` agora é chamado uma vez só (`SdOnce.h`), para não reinicializar o cartão com o arquivo de log aberto.

## Arquivos

Novos: `SDCard/hipControllers/fcNoFSR.csv`, `SdDownload.h/.cpp`, `tools/oex_sd_download.py`, `FsrFreeConfig.h`, `PhasePortrait.h`, `FsrAdaptiveRange.h`, `PelvisImu.h/.cpp`, `DataLoggerSD.h/.cpp`, `SdOnce.h`, `tools/oexlog_to_csv.py`, `Python_GUI/pages/BioFeedback4FsrPage.py`, `Python_GUI/pages/SensorsPage.py`, `Documentation/Figures/fsr_free/*.png`.
Alterados: `ExoCode.ino`, `Exo.cpp`, `Side.h/.cpp`, `SideData.h`, `JointData.h`, `Joint.cpp`, `MotorData.h`, `Motor.cpp`, `uart_commands.h`, `ParamsFromSD.cpp/.h`, `ListCtrlParams.cpp`, `ParseIni.cpp/.h`, `ControllerData.h/.cpp`, `Joint.h`, `PlottingTitles.h`, `SDCard/config.ini` (comentário), `Python_GUI/MainWindow.py`, `Python_GUI/pages/ActiveTrialPage.py`, `Python_GUI/pages/__init__.py`.
Diferenças completas: comparar este ramo com o commit base `523852a`.
