# E-Bike: assistência ao pedal e recuperação de energia na frenagem

Sistema embarcado didático em **ESP32 + ESP-IDF 6.1.1 + FreeRTOS**. Versão base,
com atuadores simbólicos: o motor é um LED RGB com PWM, o carregador regenerativo é um relé.

## 1. Pré-requisitos

- ESP32 DevKitC de 38 pinos (WROOM-32) e cabo USB que transmite dados
- ESP-IDF **v6.1.1** instalado e o ambiente exportado (PowerShell do ESP-IDF)
- Módulos: KY-013 (NTC) ou LM35, KY-020 ou módulo de inclinação com chave de bolinha,
  KY-004 × 2 (freio e botão), KY-003 (Hall), KY-019 (relé), KY-016 (RGB), KY-012 (buzzer)
- Multímetro, protoboard, jumpers, resistores (220 Ω, 1 MΩ), capacitor 100 nF, ímã

## 2. Estrutura do projeto

```
e-bike/
├── CMakeLists.txt            # projeto raiz (project(e-bike))
├── main/                     # app_main: filas, ordem de inicialização, diagnóstico
└── components/
    ├── bike_state/           # estado compartilhado protegido por mutex
    ├── actuators/            # relé do carregador, PWM do motor (LEDC), buzzer
    ├── sensors/              # ADC (NTC/LM35), inclinação, ISRs de freio/botão/Hall
    └── tasks/                # Task Freio, Roda, Inclinação, Assistência, Telemetria
```

Cada componente tem `include/` (API), `private_include/` (pontos de teste), `Kconfig.projbuild`
(pinos e constantes) e `test_apps/` (projeto de teste Unity próprio).

**Como o CMake conecta tudo.** O `CMakeLists.txt` da raiz inclui o `project.cmake` do IDF,
que descobre sozinho cada pasta dentro de `components/`. Cada componente declara:

- `SRCS` e `INCLUDE_DIRS`: o que compila e o que expõe;
- `REQUIRES`: dependências visíveis no header público (ex.: `tasks` expõe `bike_state.h`);
- `PRIV_REQUIRES`: dependências só usadas nos `.c`.

O `main` usa `PRIV_REQUIRES bike_state actuators sensors tasks`. Os `Kconfig.projbuild` entram
no `menuconfig` automaticamente. Cada `test_apps/` é um projeto separado que aponta para o
componente com `EXTRA_COMPONENT_DIRS` e usa `COMPONENTS main` para compilar só o necessário.
Nos testes, `WHOLE_ARCHIVE` é obrigatório: sem ele o linker descarta os `TEST_CASE`.

## 3. Arquitetura

```
ISR freio --q_isr_freio--> Task Freio (4) --q_eventos--> Task Assistência (3) --> motor (PWM) e buzzer
ISR botão --q_isr_botao-------------------------------------^
Task Inclinação (2) --------q_eventos------------------------^
ISR Hall --contador (portMUX)--> Task Roda (3) --q_telemetria--> Task Telemetria (1) --> UART
Todas as tasks <--> bike_state (mutex)
```

Dono único por atuador: **motor** só a Assistência; **carregador (relé)** só a Freio.
As filas e as tasks usam alocação **estática**.

### Intertravamentos da Assistência (prioridade decrescente)

| # | Condição | Motor |
|---|---|---|
| 1 | estado indisponível | corta |
| 2 | freio acionado | corta |
| 3 | inclinação perigosa | corta (+ alerta se o botão estiver apertado) |
| 4 | carregador ligado | corta |
| 5 | temperatura ≥ limite (histerese) | corta + alerta |
| 6 | sensor de temperatura inválido | corta + alerta |
| 7 | rearme pendente (soltar e apertar o botão) | corta |
| 8 | velocidade ≥ limite | desce em rampa |
| 9 | botão apertado | sobe em rampa até o duty alvo |
| 10 | botão solto | desce em rampa |

## 4. Comandos

```powershell
# firmware completo (na raiz)
idf.py menuconfig
idf.py build
idf.py -p COM3 flash monitor

# testes de um componente (troque <pasta>)
cd components/<pasta>/test_apps
idf.py set-target esp32        # só na primeira vez
idf.py -p COM3 flash monitor   # Enter e, depois, o grupo: [logica], [hw], [irq], [integ], [lab] ou *
```

| Componente | Grupos | Testes |
|---|---|---|
| bike_state | `*` | 29 |
| actuators | `*` | 35 |
| sensors | `[logica]` / `[hw]` / `[irq]` / `[lab]` | 44 / 8 / 17 / 10 |
| tasks | `*` | 180 |

Atenção: `[irq]` (sensors) e os testes do `tasks` usam GPIO 25, 26, 27 e 33 como **saída** (loopback):
**desconecte esses módulos** antes. O `[lab]` só passa com os módulos ligados. Rode o `[lab]` por grupo, nunca com `*`.

## 5. Pinos e menuconfig

| Função | GPIO | Menu | Opções principais |
|---|---|---|---|
| Relé do carregador | 23 | E-Bike - Atuadores | `BIKE_RELE_ATIVO_ALTO` |
| Motor simulado (PWM) | 22 | E-Bike - Atuadores | `BIKE_MOTOR_PWM_FREQ_HZ`, `BIKE_MOTOR_PWM_INVERTIDO` |
| Buzzer | 21 | E-Bike - Atuadores | |
| Freio | 27 | E-Bike - Sensores | `..._ATIVO_ALTO`, `..._PULLUP_INTERNO`, debounce |
| Botão de assistência | 25 | E-Bike - Sensores | idem |
| Hall | 26 | E-Bike - Sensores | `BIKE_HALL_BORDA_DESCIDA`, debounce |
| Inclinação | 33 | E-Bike - Sensores | `..._ATIVO_ALTO`, `..._PULLUP_INTERNO` |
| Temperatura (ADC1) | 34 | E-Bike - Sensores / Tipo do sensor | NTC (`R_FIXO`, `R0`, `BETA`, `NO_LADO_ALTO`) ou LM35; `OFFSET_DECI_C` |
| Parâmetros da roda | | E-Bike - Tasks | circunferência, ímãs, janela |
| Assistência | | E-Bike - Assistencia | duty, rampas, limite de velocidade, `BIKE_TEMP_PROTECAO` |

Pinos a evitar: 0, 2, 5, 12, 15 (strapping), 6 a 11 (flash), 1 e 3 (console), 34 a 39 como saída.
Pinos repetidos entre componentes são barrados em tempo de compilação.

## 6. Telemetria (UART do console, 1 linha por segundo)

```
TEL t=<ms> vel=<km/h> vmed=<km/h> vmax=<km/h> n=<amostras> pulsos=<n> frenagens=<n> freio=<0|1> carreg=<0|1> botao=<0|1> assist=<0|1> duty=<%> incl=<0|1> temp=<°C>
```

Filtre no monitor por `TEL`. A cada 10 s o bloco `diag` mostra atrasos, descartes, falhas, pilha livre e heap.

## 7. Roteiro de teste em bancada

1. Ligar o USB sem tocar em nada: relé desligado, LED do motor sem variação, `assist=0`, `temp` perto do ambiente.
2. Segurar o botão: `assistindo (motor 5%)`; o duty sobe em rampa até o valor alvo; soltar: desce em rampa.
3. Botão apertado e freio: o motor corta na hora (`freio (motor 0%)`); soltar o freio não religa (rearme); é preciso soltar e apertar o botão.
4. Passar o ímã ~1 vez por segundo: `pulsos` sobe e `vel` ≈ 7,6 km/h (roda de 2100 mm, 1 ímã).
5. Com `vel` ≥ 5 km/h, apertar o freio: o relé liga (`carreg=1`) e desliga ao soltar.
6. Inclinar: em ~0,6 s, `incl=1`; com o botão apertado, o motor corta e o buzzer toca.
7. Passada de 30 s: `atrasados=0`, `descartes=0`, `falhas=0` e `heap_livre` constante.
8. Ajustes temporários no menuconfig: limite de velocidade baixo (rampa até 0) e limite térmico perto do ambiente.

## 8. Configuração validada na bancada (09/12/2026)

Freio e botão do kit: ativo-baixo com pull-up interno. Relé do kit: ativo-baixo, alimentado a 5 V pelo HW-131.
Inclinação: módulo de chave de bolinha, ativo-alto. RGB do motor: ânodo comum. NTC com 1 MΩ e 100 nF entre S e GND.

## 9. Limitações conhecidas

- `temp=0.0` aparece também quando ainda não houve leitura válida (o estado não distingue "0 °C" de "sem leitura").
- Um sensor de temperatura solto só é detectado com o resistor de 1 MΩ do pino ao GND (o pino flutuante pode ler um valor plausível).
- A velocidade tem resolução de ~3,8 km/h por pulso (janela de 2 s) e leva ~2 s para zerar.
- Modo de baixo consumo e telemetria por MQTT **não** foram implementados.
- O `main` não tem teste automatizado: é validado pelo roteiro de bancada.
- Os testes do `tasks` mostram avisos `gpio: conflict` e `ledc` ao reinicializar o `actuators` (esperado: o `deinit` não libera os pinos de propósito, por segurança do relé).

## 10. Mapa de requisitos do plano de curso

(ver a tabela abaixo; as colunas de linha são geradas com o script da seção 11)