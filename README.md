# E-Bike: assistência ao pedal e recuperação de energia na frenagem

Firmware para ESP32 (DevKitC de 38 pinos, módulo WROOM-32) desenvolvido com o ESP-IDF v6.1.1 e o FreeRTOS nativo do ESP-IDF. Implementa a versão base de uma bicicleta com assistência ao pedal e recuperação de energia na frenagem, com atuadores simbólicos.

Todas as afirmações deste documento foram conferidas no código-fonte. Em caso de divergência entre este texto e o código, o código prevalece.

## Sumário

1. [Visão geral](#1-visão-geral)
2. [Estrutura do repositório](#2-estrutura-do-repositório)
3. [Papel de cada componente](#3-papel-de-cada-componente)
4. [Arquitetura e fluxo de funcionamento](#4-arquitetura-e-fluxo-de-funcionamento)
5. [O que o código faz](#5-o-que-o-código-faz)
6. [Pré-requisitos e configuração após o `git clone`](#6-pré-requisitos-e-configuração-após-o-git-clone)
7. [Pinos e ligação](#7-pinos-e-ligação)
8. [Testes](#8-testes)
9. [Roteiro de teste em bancada](#9-roteiro-de-teste-em-bancada)
10. [Mapa de requisitos do plano de curso](#10-mapa-de-requisitos-do-plano-de-curso)
11. [Limitações conhecidas e trabalhos futuros](#11-limitações-conhecidas-e-trabalhos-futuros)

---

## 1. Visão geral

### 1.1 Objetivo

O sistema executa, de forma concorrente, quatro funções:

- **assistência ao pedal**: um motor é acionado em rampa enquanto o botão do guidão permanece pressionado, sujeito a dez regras de intertravamento (freio, inclinação, carregador, temperatura, velocidade, rearme);
- **recuperação de energia na frenagem**: com o freio acionado e velocidade de pelo menos 5 km/h, o carregador regenerativo é ligado;
- **medição de velocidade**: os pulsos de um sensor Hall são convertidos em velocidade (km/h) e em contagem acumulada de pulsos;
- **telemetria e diagnóstico**: uma linha `TEL ...` por segundo e um bloco `diag` periódico no console serial.

### 1.2 Escopo e elementos simbólicos

| Elemento real | Elemento simbólico nesta versão | Módulo |
|---|---|---|
| Motor de assistência e seu *driver* de potência | Canal verde de um LED RGB, comandado por PWM (periférico LEDC, 10 bits, 5000 Hz por padrão) | KY-016 |
| Carregador regenerativo (conversor CC-CC) | Relé | KY-019 |
| Alerta ao condutor | *Buzzer* ativo | KY-012 |
| Manete de freio e botão de assistência | Chaves momentâneas | KY-004 |
| Sensor de velocidade da roda | Sensor Hall e ímã | KY-003 |
| Sensor de queda | Chave de inclinação (esfera) | KY-020 ou equivalente |
| Temperatura do motor ou da bateria | Termistor NTC em divisor de tensão, ou LM35 | KY-013 / KY-028 ou LM35 |

### 1.3 Diferenças em relação a um hardware real

- O PWM comandaria um *driver* de potência (ponte ou controlador de motor BLDC), e não um LED; a frequência deveria ficar acima de 20 kHz, fora da faixa audível (ajuda de `BIKE_MOTOR_PWM_FREQ_HZ`).
- O relé seria substituído por um conversor CC-CC cuja tensão mínima de entrada definiria a velocidade mínima de recuperação; hoje esse limite é a constante `VELOCIDADE_MIN_REGEN_KMH` = 5,0 km/h (`tasks_config.h`).
- O duty alvo da assistência (`BIKE_ASSIST_DUTY_ALVO_PCT`) determinaria o torque; com o LED, altera apenas o brilho.
- A rampa do motor é aplicada por software, a cada ciclo de 50 ms, porque o *fade* por hardware do LEDC não pode ser interrompido por um corte de segurança.

---

## 2. Estrutura do repositório

### 2.1 Árvore

```
e-bike/
├── CMakeLists.txt                    projeto raiz: project(e-bike)
├── README.md                         este documento
├── .gitignore                        exclui build/, sdkconfig, sdkconfig.old e artefatos
├── .clangd, .devcontainer/, .vscode/ configuração de editor e de contêiner (não fazem parte do firmware)
├── main/
│   ├── CMakeLists.txt                componente da aplicação
│   ├── Kconfig.projbuild             menu "E-Bike: Aplicacao" (diagnóstico)
│   └── main.c                        app_main: filas, ordem de inicialização, diagnóstico periódico
└── components/
    ├── bike_state/                   estado compartilhado protegido por mutex
    │   ├── CMakeLists.txt
    │   ├── bike_state.c
    │   ├── include/bike_state.h
    │   ├── private_include/bike_state_private.h     ponto de teste: handle do mutex
    │   └── test_apps/                projeto Unity (test_bike_state.c)
    ├── actuators/                    relé, PWM do motor (LEDC), alerta
    │   ├── CMakeLists.txt
    │   ├── Kconfig.projbuild         menu "E-Bike: Atuadores"
    │   ├── actuators.c
    │   ├── include/actuators.h
    │   ├── private_include/actuators_private.h      pinos e recursos do LEDC
    │   └── test_apps/                projeto Unity (test_actuators.c)
    ├── sensors/                      inclinação, temperatura (ADC) e ISRs de freio, botão e Hall
    │   ├── CMakeLists.txt
    │   ├── Kconfig.projbuild         menu "E-Bike: Sensores"
    │   ├── sensors.c                 inclinação e temperatura (consulta periódica)
    │   ├── sensors_irq.c             ISRs e API de leitura dos pinos com interrupção
    │   ├── include/sensors.h
    │   ├── include/sensors_irq.h
    │   ├── private_include/sensors_private.h        pinos, polaridades, janelas
    │   └── test_apps/                projeto Unity (test_sensors.c, test_sensors_irq.c, test_common.h)
    └── tasks/                        as cinco tasks e suas funções puras
        ├── CMakeLists.txt
        ├── Kconfig.projbuild         menu "E-Bike: Tasks"
        ├── task_freio.c
        ├── task_roda.c
        ├── task_inclinacao.c
        ├── task_assistencia.c
        ├── task_telemetria.c
        ├── include/
        │   ├── tasks_config.h        prioridades, pilhas, períodos, tamanhos de fila
        │   ├── tasks_eventos.h       evento_t (fila q_eventos)
        │   ├── tasks_amostras.h      amostra_roda_t (fila q_telemetria)
        │   └── task_<nome>.h         API de cada task (start, stop, estatísticas, funções puras)
        └── test_apps/                projeto Unity (test_fixture.c/.h e test_task_<nome>.c)
```

Cada `test_apps/` contém `CMakeLists.txt`, `sdkconfig.defaults` e `main/` (com `CMakeLists.txt`, `test_app_main.c` e os arquivos de teste).

### 2.2 Função de cada arquivo-fonte

| Arquivo | Função |
|---|---|
| `main/main.c` | Cria as quatro filas estáticas, inicializa os componentes na ordem de dependência, cria as cinco tasks e, com `BIKE_DIAGNOSTICO_PERIODO_S` > 0, imprime o bloco de diagnóstico. Confere, por `_Static_assert`, que nenhum pino de atuador coincide com um pino de sensor. |
| `bike_state.c` | Instância única de `estado_bicicleta_t`, com *setters* por grupo de campos e leitura por cópia integral (`bike_state_snapshot`), sob mutex estático. |
| `actuators.c` | Driver fino de GPIO e LEDC (relé, motor, alerta) e funções puras: conversão de % para contagem de duty, nível do relé pela polaridade e passo de rampa. |
| `sensors.c` | Entrada digital da inclinação; ADC1 *oneshot* com calibração e média; conversões NTC (modelo Beta) e LM35; filtro anti-ressalto por contagem; validação da janela de tensão. |
| `sensors_irq.c` | ISRs do freio e do botão (qualquer borda, evento em fila) e do Hall (contador); janela anti-ressalto temporal; leitura do nível real dos pinos. |
| `task_freio.c` | Task Freio e função pura `task_freio_decidir`. |
| `task_roda.c` | Task Roda e funções puras do cálculo da velocidade (`roda_*`). |
| `task_inclinacao.c` | Task Inclinação e função pura `task_inclinacao_transicao`. |
| `task_assistencia.c` | Task Assistência e função pura `assistencia_decidir` (tabela de regras). |
| `task_telemetria.c` | Task Telemetria e funções puras `telemetria_agregar` e `telemetria_formatar_linha`. |
| `test_apps/main/test_app_main.c` | Em cada projeto de teste, entrega o controle ao menu do Unity (`unity_run_menu`). |
| `components/tasks/test_apps/main/test_fixture.c` | `setUp`/`tearDown` únicos do app de teste do `tasks`: filas, componentes e pinos em laço de retorno. |

### 2.3 Como os `CMakeLists.txt` e os `Kconfig.projbuild` se conectam

- O `CMakeLists.txt` da raiz inclui `$IDF_PATH/tools/cmake/project.cmake`, que localiza automaticamente `main/` e cada subpasta de `components/`. A raiz não precisa de `EXTRA_COMPONENT_DIRS`.
- Cada componente se registra com `idf_component_register`:
  - `INCLUDE_DIRS "include"`: API pública, visível a quem depende do componente.
  - `PRIV_INCLUDE_DIRS "private_include"`: cabeçalhos internos (pinos, constantes, ponto de teste), invisíveis a outros componentes.
  - `REQUIRES`: dependência **pública**, necessária porque um cabeçalho público a expõe. Ocorre em `sensors` (`REQUIRES freertos`: `sensors_irq.h` expõe `QueueHandle_t`) e em `tasks` (`REQUIRES freertos bike_state`: os cabeçalhos das tasks expõem `QueueHandle_t` e `task_telemetria.h` expõe `estado_bicicleta_t`).
  - `PRIV_REQUIRES`: dependência usada somente nos `.c`, não propagada. Exemplos: `bike_state` (`freertos log esp_timer`), `actuators` (`esp_driver_gpio esp_driver_ledc log freertos`), `sensors` (`esp_adc esp_driver_gpio esp_timer log`), `tasks` (`actuators sensors esp_timer log`) e `main` (`freertos bike_state actuators sensors tasks log esp_system`).
- Cada `Kconfig.projbuild` na raiz de um componente é lido automaticamente pelo `menuconfig` de todo projeto que inclui o componente; nenhum `CMakeLists.txt` o referencia. Os símbolos tornam-se macros `CONFIG_*` em `sdkconfig.h`.
- Cada `test_apps/` é um projeto ESP-IDF independente, com `build/` e `sdkconfig` próprios:
  - `set(EXTRA_COMPONENT_DIRS ...)` aponta para o componente sob teste (a pasta pai); o `test_apps` do `tasks` aponta também para `bike_state`, `actuators` e `sensors`.
  - `set(COMPONENTS main)` restringe a compilação a `main` e às suas dependências.
  - No `main/CMakeLists.txt`, `SRC_DIRS "."` compila todo `.c` da pasta, `PRIV_INCLUDE_DIRS "../../private_include"` dá acesso deliberado aos cabeçalhos internos (exceto no `tasks`, cujas funções puras estão em `include/`) e `WHOLE_ARCHIVE` impede que o *linker* descarte os objetos de teste: `TEST_CASE` registra cada teste por construtor estático, sem referência direta, e sem `WHOLE_ARCHIVE` o menu do Unity aparece vazio.
  - `sdkconfig.defaults` define `CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0=n`, porque o menu do Unity lê a UART por consulta periódica e ocupa a CPU 0, de modo que a task IDLE0 não alimentaria o *task watchdog*.

---

## 3. Papel de cada componente

A ordem de dependência é `bike_state` → `actuators` → `sensors` → `tasks` → `main`.

### 3.1 `bike_state`

**Responsabilidade.** Armazenar o valor mais recente de cada grandeza da bicicleta (`estado_bicicleta_t`: velocidade, pulsos, frenagens, freio, carregador, assistência solicitada e ativa, inclinação, temperatura, duty do motor, carimbo de tempo) e serializar o acesso. Não aplica regras.

**API pública** (`bike_state.h`):

| Função | Descrição |
|---|---|
| `bike_state_init` | Cria o mutex estático e zera o estado. |
| `bike_state_deinit` | Destrói o mutex (uso em testes). |
| `bike_state_snapshot` | Copia o estado inteiro sob o mutex. |
| `bike_state_set_velocidade` | Grava velocidade e pulsos acumulados (Task Roda). |
| `bike_state_set_freio` | Grava freio e carregador juntos (Task Freio). |
| `bike_state_set_assistencia_solicitada` | Grava o botão filtrado (Task Assistência). |
| `bike_state_set_assistencia` | Grava assistência ativa e duty, saturado em 100 % (Task Assistência). |
| `bike_state_set_inclinada` | Grava a inclinação confirmada (Task Inclinação). |
| `bike_state_set_temperatura` | Grava a temperatura; rejeita NaN, infinito e valores fora de [-273,15; 150] °C (Task Assistência). |
| `bike_state_incrementar_frenagens` | Incrementa o contador de frenagens (Task Freio). |

**Kconfig.** Nenhum.

**Recursos compartilhados.** `s_estado` e `s_mutex` (mutex estático com herança de prioridade). Espera máxima pelo mutex: `BIKE_STATE_TIMEOUT_MS` = 20 ms; excedido o prazo, a função devolve `ESP_ERR_TIMEOUT` e registra `ESP_LOGE`.

**Contexto de execução.** Task chamadora; nenhuma função pode ser chamada de ISR.

### 3.2 `actuators`

**Responsabilidade.** Driver dos três atuadores, sem regras de decisão. Princípio de segurança: todo atuador parte desligado e qualquer falha deve deixá-lo desligado.

**API pública** (`actuators.h`):

| Função | Descrição |
|---|---|
| `actuators_init` | Configura relé e alerta já desligados e o LEDC com duty 0. |
| `actuators_deinit` | Leva tudo ao estado seguro, para o canal LEDC e marca "não inicializado". |
| `actuators_carregador_set` | Liga ou desliga o relé respeitando a polaridade. |
| `actuators_carregador_esta_ligado` | Lê o nível elétrico real do pino do relé. |
| `actuators_motor_set_duty_pct` | Aplica o duty do motor (0 a 100 %). |
| `actuators_motor_get_duty_pct` | Devolve o último duty aplicado com sucesso. |
| `actuators_alerta_set` | Liga ou desliga o *buzzer*. |
| `actuators_desligar_tudo` | Motor a 0 %, carregador desligado, alerta desligado, nessa ordem. |
| `actuators_rampa_proximo_passo` | Função pura: próximo duty de uma rampa limitada a `passo_pct`. |
| `actuators_pct_para_duty` | Função pura: % para contagem de 10 bits, com arredondamento. |
| `actuators_nivel_rele` | Função pura: nível lógico do pino do relé dada a polaridade. |

**Kconfig.** Menu "E-Bike: Atuadores" (seção 6.6).

**Recursos compartilhados.** `s_inicializado` e `s_motor_pct`, protegidos pela seção crítica `s_mux` (`portMUX`); periféricos com dono único (relé: Task Freio; motor e alerta: Task Assistência). Não há mutex neste componente.

**Contexto de execução.** Task chamadora; as funções com hardware não podem ser chamadas de ISR; as funções puras podem ser chamadas de qualquer contexto. Nenhuma função bloqueia.

### 3.3 `sensors`

**Responsabilidade.** Leitura de todos os sensores. `sensors.c` trata os lidos por consulta periódica (inclinação e temperatura); `sensors_irq.c` trata os lidos por interrupção (freio, botão, Hall).

**API pública** (`sensors.h`):

| Função | Descrição |
|---|---|
| `sensors_init` / `sensors_deinit` | Configura e libera o GPIO da inclinação, o ADC1 e a calibração. |
| `sensors_inclinacao_ler_bruto` | Lê a inclinação sem filtro, com a polaridade aplicada. |
| `sensors_ntc_ler_mv` | Média de `BIKE_NTC_AMOSTRAS` conversões, em mV calibrados. |
| `sensors_temperatura_ler` | Temperatura em °C (NTC ou LM35), com validação da tensão e do resultado. |
| `sensors_adc_mv_valido` | Função pura: tensão dentro de [250; 3100] mV. |
| `sensors_ntc_params_padrao` | Parâmetros do NTC a partir do menuconfig. |
| `sensors_ntc_resistencia_ohms` | Função pura: resistência do NTC pelo divisor. |
| `sensors_ntc_resistencia_para_celsius` | Função pura: modelo Beta. |
| `sensors_ntc_mv_para_celsius` | Função pura: tensão para °C, com offset. |
| `sensors_lm35_mv_para_celsius` | Função pura: 10 mV/°C, com offset. |
| `sensors_nivel_para_ativo` | Função pura: nível do pino para "ativo", dada a polaridade. |
| `sensors_debounce_init` / `sensors_debounce_passo` | Filtro anti-ressalto por contagem de leituras iguais. |

**API pública** (`sensors_irq.h`):

| Função | Descrição |
|---|---|
| `sensors_irq_init` | Configura os pinos, instala o serviço de ISR, registra as ISRs e só então arma as interrupções. |
| `sensors_irq_deinit` | Desarma e remove as ISRs; preserva o serviço de ISR, que é compartilhado. |
| `sensors_freio_acionado` | Nível real do pino do freio, com polaridade. |
| `sensors_botao_pressionado` | Nível real do pino do botão, com polaridade. |
| `sensors_hall_pulsos_coletar` | Lê e zera, na mesma seção crítica, o contador de pulsos do Hall. |
| `sensors_eventos_perdidos_obter` | Total de eventos descartados pelas ISRs por fila cheia. |
| `sensors_janela_aceita` | Função pura: aceitação de uma borda pela janela temporal. |

**Kconfig.** Menu "E-Bike: Sensores" (seção 6.6).

**Recursos compartilhados.** `s_hall_pulsos`, `s_perdidos` e `s_inicializado` de `sensors_irq.c`, protegidos por `s_mux` (`portMUX`, variante `_ISR` dentro das ISRs); `s_inicializado` de `sensors.c`, protegido por outro `s_mux`; handles do ADC (`s_adc`, `s_cali`, `s_canal`), escritos apenas por `init`/`deinit`, com leitor único (Task Assistência).

**Contexto de execução.** ISRs `isr_entrada_digital` e `isr_hall`, no serviço de ISR por pino do driver GPIO, instalado com *flag* 0 (ISR fora da IRAM). As demais funções executam na task chamadora e não podem ser chamadas de ISR.

### 3.4 `tasks`

**Responsabilidade.** As cinco tasks do sistema e as funções puras de decisão de cada uma. Os parâmetros de escalonamento estão em `tasks_config.h`; os parâmetros físicos ajustáveis, no Kconfig.

**API pública** (cada `task_<nome>.h` oferece o mesmo conjunto de ciclo de vida):

| Função | Descrição |
|---|---|
| `task_<nome>_start` | Valida e copia a configuração, zera as estatísticas e cria a task com `xTaskCreateStatic`. |
| `task_<nome>_stop` | Pede o término, aguarda o semáforo de fim com prazo e libera o bloco de controle. |
| `task_<nome>_stats_obter` | Copia as estatísticas da task sob `portMUX`. |
| `task_<nome>_stack_livre_bytes` | Menor sobra de pilha observada (`uxTaskGetStackHighWaterMark`), em bytes. |
| `task_freio_decidir` | Função pura: ligar, desligar ou manter o carregador. |
| `roda_velocidade_kmh`, `roda_janela_init`, `roda_janela_adicionar`, `roda_janela_velocidade_kmh`, `roda_velocidade_plausivel`, `roda_intervalo_valido` | Funções puras do cálculo da velocidade e da janela móvel. |
| `task_inclinacao_transicao` | Função pura: evento gerado por uma mudança de estado confirmada. |
| `assistencia_params_padrao`, `assistencia_memoria_init`, `assistencia_decidir`, `assistencia_motivo_str` | Funções puras das regras de intertravamento. |
| `telemetria_agregar`, `telemetria_formatar_linha` | Funções puras de agregação e de formatação da linha `TEL`. |

**Kconfig.** Menu "E-Bike: Tasks" (seção 6.6).

**Recursos compartilhados.** Em cada `task_*.c`: `s_stats`, `s_rodando`, `s_parar` e `s_handle` sob `s_mux` (`portMUX`); `s_cfg` e o período, escritos antes de criar a task; semáforo binário estático `s_sem_fim` (sinal de término). Externos: filas, `bike_state` e atuadores (tabela da seção 4.5).

**Contexto de execução.** Cada task em contexto próprio; as funções de API na task chamadora; nenhuma pode ser chamada de ISR. As funções puras não acessam estado global.

### 3.5 `main`

**Responsabilidade.** Integração: filas, ordem de inicialização, criação das tasks e diagnóstico. Não contém lógica de controle.

**Funções.** `app_main` (ponto de entrada), `exigir` (aborta se um handle de fila for NULL) e `imprimir_diagnostico` (bloco `diag`).

**Kconfig.** Menu "E-Bike: Aplicacao" (seção 6.6).

**Contexto de execução.** Task principal do ESP-IDF (`main_task`, prioridade `ESP_TASK_MAIN_PRIO` = 1, pilha `CONFIG_ESP_MAIN_TASK_STACK_SIZE`, padrão 3584 bytes). Com `BIKE_DIAGNOSTICO_PERIODO_S` > 0, `app_main` não retorna; com 0, retorna depois de criar as tasks.

---

## 4. Arquitetura e fluxo de funcionamento

### 4.1 Tasks, ISRs, filas e mutex

| Task | Prioridade | Pilha (bytes) | Ativação |
|---|---|---|---|
| Freio | 4 (`PRIO_FREIO`) | 3072 | evento de `q_isr_freio` ou, sem evento, a cada 100 ms (`FREIO_REAVALIAR_MS`) |
| Roda | 3 (`PRIO_RODA`) | 3072 | período fixo de 500 ms (`RODA_PERIODO_MS`, `xTaskDelayUntil`) |
| Assistência | 3 (`PRIO_ASSISTENCIA`) | 4096 | ciclo de 50 ms (`ASSIST_PERIODO_MS`) ou evento de `q_eventos` |
| Inclinação | 2 (`PRIO_INCLINACAO`) | 3072 | período fixo de 200 ms (`INCLINACAO_PERIODO_MS`, `xTaskDelayUntil`) |
| Telemetria | 1 (`PRIO_TELEMETRIA`) | 4096 | período fixo de 1000 ms (`TELEMETRIA_PERIODO_MS`, `xTaskDelayUntil`) |
| `app_main` (diagnóstico) | 1 | 3584 (padrão do ESP-IDF) | a cada `BIKE_DIAGNOSTICO_PERIODO_S` s (`vTaskDelay`) |

Diagrama (a): produtores e consumidores de cada canal de comunicação.

```mermaid
flowchart LR
    subgraph ISR["ISRs (sensors_irq.c)"]
        IF["isr_entrada_digital<br/>freio"]
        IB["isr_entrada_digital<br/>botão"]
        IH["isr_hall"]
    end

    QF[["q_isr_freio<br/>4 x sensors_evt_t"]]
    QB[["q_isr_botao<br/>4 x sensors_evt_t"]]
    QE[["q_eventos<br/>8 x evento_t"]]
    QT[["q_telemetria<br/>4 x amostra_roda_t"]]
    CH[("s_hall_pulsos<br/>portMUX")]
    BS[("bike_state<br/>s_mutex, 20 ms")]

    TF["Task Freio<br/>prio 4"]
    TR["Task Roda<br/>prio 3"]
    TA["Task Assistência<br/>prio 3"]
    TI["Task Inclinação<br/>prio 2"]
    TT["Task Telemetria<br/>prio 1"]

    RELE{{"Relé do carregador"}}
    MOTOR{{"Motor PWM e alerta"}}
    UART{{"UART0: linha TEL"}}

    IF -- xQueueSendFromISR --> QF
    IB -- xQueueSendFromISR --> QB
    IH -- incrementa --> CH

    QF -- xQueueReceive --> TF
    QB -- "esvaziada (contagem)" --> TA
    TF -- "xQueueSend, timeout 0" --> QE
    TI -- "xQueueSend, timeout 0" --> QE
    QE -- xQueueReceive --> TA
    CH -- "sensors_hall_pulsos_coletar" --> TR
    TR -- "xQueueSend, timeout 0" --> QT
    QT -- "xQueueReceive, timeout 0" --> TT

    TF -- "set_freio, incrementar_frenagens" --> BS
    TR -- set_velocidade --> BS
    TI -- set_inclinada --> BS
    TA -- "set_assistencia*, set_temperatura" --> BS
    BS -- snapshot --> TF
    BS -- snapshot --> TA
    BS -- snapshot --> TT

    TF -- dono único --> RELE
    TA -- dono único --> MOTOR
    TT --> UART
```

O botão gera eventos em `q_isr_botao`, mas a Task Assistência apenas os conta (`eventos_botao`); a decisão usa o nível do pino lido a cada ciclo (`sensors_botao_pressionado`) e filtrado por `ASSIST_BOTAO_AMOSTRAS` = 2 leituras.

### 4.2 Sequência de inicialização de `app_main`

Diagrama (b):

```mermaid
sequenceDiagram
    participant M as app_main
    participant Q as FreeRTOS (filas)
    participant BS as bike_state
    participant A as actuators
    participant S as sensors
    participant I as sensors_irq
    participant T as tasks

    M->>Q: 1. xQueueCreateStatic x4 (q_isr_freio, q_isr_botao, q_eventos, q_telemetria)
    M->>M: exigir(): aborta se algum handle for NULL
    M->>BS: 2. bike_state_init (cria o mutex, zera o estado)
    M->>A: 3. actuators_init (relé e alerta desligados, motor 0 %)
    M->>S: 4. sensors_init (GPIO da inclinação, ADC1, calibração)
    M->>I: 5. sensors_irq_init(q_isr_freio, q_isr_botao) (arma as interrupções por último)
    M->>T: 6a. task_freio_start (prio 4)
    M->>T: 6b. task_assistencia_start (motor 0 % e alerta desligado antes de criar a task)
    M->>T: 6c. task_roda_start (prio 3)
    M->>T: 6d. task_inclinacao_start (prio 2)
    M->>T: 6e. task_telemetria_start (prio 1)
    M->>M: log "e-bike: pronta (...)"
    alt BIKE_DIAGNOSTICO_PERIODO_S > 0
        loop a cada N s
            M->>M: vTaskDelay e imprimir_diagnostico
        end
    else BIKE_DIAGNOSTICO_PERIODO_S = 0
        M->>M: log "diagnostico desligado; app_main retorna"
    end
```

Justificativa da ordem (cabeçalho de `main.c`):

1. **Filas** antes de qualquer produtor: ISRs e tasks recebem os identificadores na inicialização.
2. **`bike_state`** antes das tasks: todas usam o mutex. As ISRs não acessam o `bike_state`.
3. **`actuators`** antes de qualquer task capaz de comandá-los: os atuadores ficam no estado seguro desde o início.
4. **`sensors`**: GPIO da inclinação e ADC1, lidos por consulta periódica.
5. **`sensors_irq`** somente depois das filas e do estado: uma borda anterior não teria fila de destino. Dentro da função, as interrupções são armadas apenas depois de registrados os *handlers*.
6. **Tasks** da mais crítica para a menos crítica (Freio, Assistência, Roda, Inclinação, Telemetria), para que a proteção esteja ativa antes das funções auxiliares.

Toda etapa é verificada com `ESP_ERROR_CHECK`: uma falha chama `abort()` e reinicia o sistema. Não existe partida parcial.

### 4.3 Regras de intertravamento da Assistência

As regras estão em `assistencia_decidir` (`task_assistencia.c`), função pura chamada a cada avaliação. Antes das regras, são atualizadas as duas histereses (temperatura e velocidade). As regras 1 a 6 cortam o motor imediatamente (sem rampa) e marcam o rearme como pendente; as regras 8 e 10 reduzem em rampa.

Diagrama (c):

```mermaid
flowchart TD
    START(["assistencia_decidir"]) --> H1["Histerese térmica (se protecao_termica):<br/>temp >= limite: bloqueia<br/>temp <= retomada: libera<br/>entre os dois: mantém"]
    H1 --> H2["Histerese de velocidade:<br/>v >= limite ou NaN: bloqueia<br/>v <= limite - histerese: libera"]
    H2 --> R1{"1. estado_valido?"}
    R1 -- não --> C1["CORTE, sem alerta<br/>'estado indisponivel'<br/>rearme pendente"]
    R1 -- sim --> R2{"2. freio acionado?"}
    R2 -- sim --> C2["CORTE, sem alerta<br/>'freio'<br/>rearme pendente"]
    R2 -- não --> R3{"3. inclinada?"}
    R3 -- sim --> C3["CORTE, alerta = botão<br/>'inclinacao perigosa'<br/>rearme pendente"]
    R3 -- não --> R4{"4. carregador ligado?"}
    R4 -- sim --> C4["CORTE, sem alerta<br/>'carregador ligado'<br/>rearme pendente"]
    R4 -- não --> R5{"5. proteção térmica e<br/>bloqueio térmico?"}
    R5 -- sim --> C5["CORTE, com alerta<br/>'temperatura alta'<br/>rearme pendente"]
    R5 -- não --> R6{"6. proteção térmica e<br/>temperatura inválida?"}
    R6 -- sim --> C6["CORTE, com alerta<br/>'sensor de temperatura invalido'<br/>rearme pendente"]
    R6 -- não --> R7{"7. rearme pendente?"}
    R7 -- "sim, botão pressionado" --> C7["CORTE, sem alerta<br/>'aguardando soltar o botao'"]
    R7 -- "sim, botão solto" --> RA["rearme concluído"]
    R7 -- não --> R8
    RA --> R8{"8. bloqueio de velocidade?"}
    R8 -- sim --> C8["RAMPA até 0 %<br/>'velocidade acima do limite'"]
    R8 -- não --> R9{"9. botão pressionado?"}
    R9 -- sim --> C9["RAMPA até BIKE_ASSIST_DUTY_ALVO_PCT<br/>'assistindo'"]
    R9 -- não --> C10["10. RAMPA até 0 %<br/>'botao solto'"]
```

Na partida, `assistencia_memoria_init` inicia com o rearme pendente: um botão pressionado durante a partida não liga o motor.

### 4.4 Sequência de um evento de frenagem

Diagrama (d): freio acionado com a assistência ativa e velocidade de pelo menos 5 km/h.

```mermaid
sequenceDiagram
    participant HW as Pino do freio
    participant ISR as isr_entrada_digital
    participant QF as q_isr_freio
    participant TF as Task Freio (prio 4)
    participant ACT as actuators
    participant BS as bike_state
    participant QE as q_eventos
    participant TA as Task Assistência (prio 3)

    HW->>ISR: borda (qualquer)
    ISR->>ISR: sensors_janela_aceita (BIKE_FREIO_DEBOUNCE_MS)
    ISR->>QF: xQueueSendFromISR(sensors_evt_t)
    ISR-->>TF: portYIELD_FROM_ISR (desperta a task)
    TF->>TF: vTaskDelay(FREIO_ASSENTAR_MS = debounce + 5 ms)
    TF->>QF: xQueueReset (descarta ressaltos)
    TF->>HW: sensors_freio_acionado (relê o pino)
    TF->>ACT: actuators_carregador_esta_ligado
    TF->>BS: bike_state_snapshot (velocidade)
    TF->>TF: task_freio_decidir: LIGAR_CARREGADOR
    TF->>ACT: actuators_carregador_set(true) e releitura do relé
    TF->>BS: bike_state_set_freio(true, carregador)
    TF->>BS: bike_state_incrementar_frenagens
    TF->>QE: xQueueSend(EVT_FREIO_ACIONADO, timeout 0)
    Note over TF: log "freio ACIONADO (... km/h, carregador ligado)"
    QE-->>TA: xQueueReceive desperta antes do fim do ciclo
    TA->>BS: bike_state_snapshot (freio = true)
    TA->>TA: assistencia_decidir: regra 2, CORTE
    TA->>ACT: actuators_motor_set_duty_pct(0), sem rampa
    TA->>BS: bike_state_set_assistencia(false, 0)
    Note over TA: log "freio (motor 0%)"
```

A Task Freio nunca altera o motor: o corte é sempre feito pela Task Assistência, que desperta pelo evento ou, na falta dele, em até um ciclo de 50 ms, ao ler `freio_acionado` no `bike_state`.

### 4.5 Recursos compartilhados do sistema

Consolidação das tabelas dos cabeçalhos de arquivo.

| Recurso | Tipo | Proprietário (definição) | Escritores | Leitores | Proteção |
|---|---|---|---|---|---|
| `q_isr_freio` | fila estática, 4 × `sensors_evt_t` | `main.c` | ISR `isr_entrada_digital` (freio) | Task Freio (`xQueueReceive`, `xQueueReset`) | primitiva do FreeRTOS; envio da ISR sem bloqueio; descarte contado em `s_perdidos` |
| `q_isr_botao` | fila estática, 4 × `sensors_evt_t` | `main.c` | ISR `isr_entrada_digital` (botão) | Task Assistência (`xQueueReceive`, timeout 0) | idem |
| `q_eventos` | fila estática, 8 × `evento_t` | `main.c` | Task Freio, Task Inclinação (`xQueueSend`, timeout 0) | Task Assistência | primitiva do FreeRTOS; descarte contado no produtor (`eventos_descartados`) |
| `q_telemetria` | fila estática, 4 × `amostra_roda_t` | `main.c` | Task Roda (`xQueueSend`, timeout 0) | Task Telemetria (`xQueueReceive`, timeout 0) | primitiva do FreeRTOS; descarte contado (`amostras_descartadas`) |
| `s_buf_*`, `s_ctl_*` | buffers e estruturas de controle das filas | `main.c` | FreeRTOS, via API de fila | FreeRTOS | acesso exclusivo pela API |
| `s_estado` | `estado_bicicleta_t` | `bike_state.c` | Freio (freio, carregador, frenagens), Roda (velocidade, pulsos), Inclinação, Assistência (botão, assistência, duty, temperatura) | Freio, Assistência, Telemetria (`bike_state_snapshot`) | mutex estático `s_mutex`, timeout de 20 ms |
| `s_mutex` | `SemaphoreHandle_t` (mutex estático) | `bike_state.c` | `bike_state_init`, `bike_state_deinit` | todas as funções da API | ordem de inicialização (criado antes das tasks) |
| `s_hall_pulsos` | `uint32_t` | `sensors_irq.c` | `isr_hall` (incrementa); `sensors_irq_init` e `sensors_hall_pulsos_coletar` (zeram) | Task Roda (`sensors_hall_pulsos_coletar`) | `portMUX` `s_mux` de `sensors_irq.c` |
| `s_perdidos` | `uint32_t` | `sensors_irq.c` | `isr_entrada_digital` (fila cheia); `sensors_irq_init` (zera) | `app_main` (`sensors_eventos_perdidos_obter`) | `portMUX` `s_mux` de `sensors_irq.c` |
| `s_freio`, `s_botao`, `s_hall_ultimo_us` | estado das entradas com interrupção | `sensors_irq.c` | `sensors_irq_init`/`deinit` (interrupção desarmada); ISRs (`ultimo_us`) | ISRs | escritor único em cada fase |
| `s_inicializado`, `s_adc`, `s_cali`, `s_canal` | estado do ADC | `sensors.c` | `sensors_init`, `sensors_deinit` | `sensors_ntc_ler_mv` (Task Assistência) | `portMUX` `s_mux` para a *flag*; handles escritos só fora do estado inicializado; leitor único |
| `s_inicializado`, `s_motor_pct` | estado dos atuadores | `actuators.c` | `actuators_init`, `actuators_deinit`, `actuators_motor_set_duty_pct` | funções do `actuators` | `portMUX` `s_mux` de `actuators.c` |
| Relé do carregador | GPIO | `actuators.c` | Task Freio | Task Freio (`actuators_carregador_esta_ligado`) | dono único |
| Motor (LEDC canal 0) e alerta | LEDC e GPIO | `actuators.c` | Task Assistência e `task_assistencia_start` | Task Assistência (`actuators_motor_get_duty_pct`) | dono único |
| `s_stats` de cada task | `task_*_stats_t` | `task_*.c` | a própria task; `task_*_start` (zera) | `app_main` (`task_*_stats_obter`) | `portMUX` `s_mux` de cada `task_*.c` |
| `s_handle`, `s_rodando`, `s_parar` | controle de ciclo de vida | `task_*.c` | `task_*_start`, `task_*_stop` | a própria task; `task_*_stack_livre_bytes` | `portMUX` `s_mux` de cada `task_*.c` |
| `s_cfg`, período | configuração copiada | `task_*.c` | `task_*_start` (antes de criar a task) | a própria task; `task_*_stop` | ordem: escritos antes de a task existir |
| `s_sem_fim` | semáforo binário estático | `task_*.c` | a própria task (`xSemaphoreGive` ao terminar) | `task_*_stop` (`xSemaphoreTake` com prazo); `task_*_start` (esvazia) | primitiva do FreeRTOS |

Nenhuma função toma mais de um mutex; não existe ordem de aquisição a respeitar. As seções críticas em `portMUX` contêm apenas leituras e atribuições, sem chamada de driver nem de log.

---

## 5. O que o código faz

### 5.1 Task Freio (`task_freio.c`)

- **Prioridade** 4; **pilha** 3072 bytes.
- **Entradas**: eventos de `q_isr_freio`; nível do pino do freio; estado do relé; velocidade do `bike_state`.
- **Saídas**: relé do carregador; `bike_state_set_freio`; `bike_state_incrementar_frenagens`; eventos `EVT_FREIO_ACIONADO` e `EVT_FREIO_SOLTO` em `q_eventos`.
- **Laço**: bloqueia em `xQueueReceive` com timeout de 100 ms (`FREIO_REAVALIAR_MS`). Com evento, aguarda o contato assentar por `FREIO_ASSENTAR_MS` (= `BIKE_FREIO_DEBOUNCE_MS` + 5 ms, 25 ms com o padrão) e esvazia a fila (`xQueueReset`). Em seguida, com ou sem evento, executa `avaliar`.
- **Decisão** (`task_freio_decidir`): liga o carregador se o freio estiver acionado, a velocidade for de pelo menos 5 km/h e o carregador estiver desligado; desliga-o se estiver ligado e o freio estiver solto ou a velocidade for inferior a 5 km/h. Velocidade NaN equivale a parado. Com o `bike_state` indisponível, a velocidade assumida é 0 e o carregador não liga.
- O `bike_state` só é escrito quando freio ou carregador mudam. Em cada transição do freio, a frenagem é contada (somente ao acionar) e o evento é enviado depois do comando do relé.
- **Logs**: `freio ACIONADO (%.1f km/h, carregador ligado|desligado)`, `freio solto`; o `actuators` registra `carregador LIGADO` ou `carregador desligado` a cada comando do relé.

### 5.2 Task Roda (`task_roda.c`)

- **Prioridade** 3; **pilha** 3072 bytes; **período** 500 ms com `xTaskDelayUntil`.
- **Entrada**: pulsos do Hall (`sensors_hall_pulsos_coletar`, leitura e zeramento atômicos).
- **Saídas**: `bike_state_set_velocidade`; amostra `amostra_roda_t` em `q_telemetria` (timeout 0).
- **Cálculo da velocidade**:
  - Intervalo **real** desde a última coleta (`esp_timer_get_time`), e não o período nominal. Se o intervalo for menor que 50 % do período (`RODA_INTERVALO_MIN_PCT`), a coleta é adiada e os pulsos permanecem no contador.
  - Velocidade de uma coleta: `v = (pulsos / pulsos_por_volta) × circunferência_mm / intervalo_ms × 3,6` (km/h), em `roda_velocidade_kmh`.
  - Coleta com velocidade fora de [0; 80] km/h (`VELOCIDADE_MAX_PLAUSIVEL_KMH`) é descartada inteira, inclusive os pulsos, e contada em `leituras_implausiveis` (log `amostra descartada: ...`).
  - Janela móvel circular de `BIKE_RODA_JANELA_AMOSTRAS` coletas (padrão 4, máximo `RODA_JANELA_MAX` = 16): a velocidade publicada é a soma dos pulsos dividida pela soma dos intervalos.
  - Se o resultado da janela não for plausível, publica-se a última velocidade válida.
- **Resolução**: com os padrões (2100 mm, 1 ímã, janela de 4 × 500 ms ≈ 2 s), um pulso na janela corresponde a cerca de 3,8 km/h; um pulso por segundo corresponde a cerca de 7,6 km/h. Após a parada, a velocidade leva cerca de uma janela (≈ 2 s) para chegar a zero.

### 5.3 Task Inclinação (`task_inclinacao.c`)

- **Prioridade** 2; **pilha** 3072 bytes; **período** 200 ms com `xTaskDelayUntil`.
- Lê o sensor sem filtro (`sensors_inclinacao_ler_bruto`) e aplica o filtro anti-ressalto por contagem: a mudança só é aceita após `BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO` leituras iguais e consecutivas (padrão 3, cerca de 600 ms).
- Gera evento somente na **transição** do estado confirmado (`task_inclinacao_transicao`): `EVT_INCLINACAO_PERIGOSA` (falso para verdadeiro) ou `EVT_INCLINACAO_NORMAL`. O `bike_state` é gravado antes do envio do evento.
- O filtro parte do estado "normal". Em falha de leitura, o último estado é mantido e a falha é contada; o log de erro é emitido uma vez por sequência de falhas.
- **Log**: `inclinacao PERIGOSA` ou `inclinacao normal`.

### 5.4 Task Assistência (`task_assistencia.c`)

- **Prioridade** 3; **pilha** 4096 bytes; **ciclo** 50 ms (`ASSIST_PERIODO_MS`).
- **Dona única** do motor e do alerta. `task_assistencia_start` leva o motor a 0 % e o alerta a desligado antes de criar a task; ao terminar, a task repete o estado seguro e publica assistência inativa.
- **Despertar**: `xQueueReceive` em `q_eventos` com prazo até o próximo ciclo. Um evento (freio ou inclinação) provoca uma avaliação imediata, sem avançar a rampa; o fim do prazo executa o ciclo periódico.
- **Ciclo periódico**: esvazia e conta as filas `q_eventos` e `q_isr_botao`; lê o botão e aplica o filtro de 2 leituras (`ASSIST_BOTAO_AMOSTRAS`, cerca de 100 ms); lê a temperatura a cada 1000 ms (`ASSIST_TEMP_PERIODO_MS`, a cada 20 ciclos, começando no primeiro); avalia com passo de rampa.
- **Avaliação**: monta a entrada a partir do `bike_state` (freio, inclinação, carregador, velocidade), do botão filtrado e da última temperatura; chama `assistencia_decidir`; lê o duty real do motor (`actuators_motor_get_duty_pct`) e:
  - em CORTE, aplica 0 % imediatamente;
  - em RAMPA, aplica `actuators_rampa_proximo_passo` com `BIKE_ASSIST_PASSO_SUBIDA_PCT` (padrão 5 % por ciclo) ou `BIKE_ASSIST_PASSO_DESCIDA_PCT` (padrão 10 % por ciclo). Com os padrões, 0 a 60 % em 12 ciclos (cerca de 0,6 s) e 60 % a 0 em 6 ciclos (cerca de 0,3 s).
- **Rearme**: após qualquer bloqueio das regras 1 a 6 e na partida, o motor só volta depois que o botão é solto e pressionado novamente (regra 7).
- **Histerese térmica** (com `BIKE_TEMP_PROTECAO` = y): bloqueio a partir de `BIKE_TEMP_LIMITE_C` (padrão 70 °C); liberação somente com temperatura menor ou igual a `BIKE_TEMP_RETOMADA_C` (padrão 60 °C); entre os dois valores, o estado anterior é mantido. `_Static_assert` exige retomada menor que o limite.
- **Temperatura inválida**: a leitura só passa a ser considerada inválida após 3 falhas consecutivas (`ASSIST_TEMP_FALHAS_MAX`, cerca de 3 s); até lá, prevalece a última leitura válida. Antes da primeira leitura válida, a temperatura é tratada como inválida.
- **Histerese de velocidade**: bloqueio com velocidade maior ou igual a `BIKE_ASSIST_VEL_LIMITE_KMH` (padrão 25 km/h) ou NaN; liberação com velocidade menor ou igual a limite − `BIKE_ASSIST_VEL_HISTERESE_KMH` (padrão 23 km/h). O bloqueio de velocidade reduz em rampa e não exige rearme.
- **Logs**: uma linha `ESP_LOGI` a cada mudança de motivo, no formato `<motivo> (motor <duty>%)`, com os motivos `estado indisponivel`, `freio`, `inclinacao perigosa`, `carregador ligado`, `temperatura alta`, `sensor de temperatura invalido`, `aguardando soltar o botao`, `velocidade acima do limite`, `assistindo`, `botao solto`.

### 5.5 Task Telemetria (`task_telemetria.c`)

- **Prioridade** 1; **pilha** 4096 bytes; **período** 1000 ms com `xTaskDelayUntil`.
- Esvazia `q_telemetria` sem bloquear (até 16 amostras, `TELEMETRIA_AMOSTRAS_MAX`), obtém o *snapshot* do `bike_state`, agrega as amostras e entrega a linha ao escritor (padrão: `printf` no console, UART0). Sem *snapshot*, nenhuma linha é emitida e a falha é contada.
- **Agregação** (`telemetria_agregar`): ignora amostras NaN, infinitas ou negativas; `vmed` é a média ponderada pelo intervalo de cada amostra; `vmax` é o maior valor; `n` é o número de amostras válidas.
- **Formato da linha** (`telemetria_formatar_linha`, buffer de 384 bytes; linha que não couber é descartada, nunca truncada):

```
TEL t=<ms> vel=<km/h> vmed=<km/h> vmax=<km/h> n=<amostras> pulsos=<n> frenagens=<n> freio=<0|1> carreg=<0|1> botao=<0|1> assist=<0|1> duty=<%> incl=<0|1> temp=<graus C>
```

| Campo | Origem |
|---|---|
| `t` | `esp_timer_get_time() / 1000`, ms desde a partida |
| `vel` | `velocidade_kmh` do `bike_state` (janela móvel da Task Roda), uma casa decimal |
| `vmed`, `vmax`, `n` | agregação das amostras recebidas no ciclo |
| `pulsos` | `pulsos_total` (pulsos aceitos desde a partida da Task Roda) |
| `frenagens` | `contador_frenagens` |
| `freio`, `carreg` | `freio_acionado`, `carregador_ligado` |
| `botao`, `assist`, `duty` | `assistencia_solicitada` (botão filtrado), `assistencia_ativa` (duty > 0), `motor_duty_pct` |
| `incl` | `inclinada` |
| `temp` | `temperatura_c`, uma casa decimal; vale 0.0 enquanto não houver leitura válida |

### 5.6 Bloco de diagnóstico (`main.c: imprimir_diagnostico`)

A cada `BIKE_DIAGNOSTICO_PERIODO_S` segundos (padrão 10 s), seis linhas com a etiqueta `diag`:

```
freio       frenagens=.. descartes=.. falhas=.. pilha_livre=..
roda        ciclos=.. atrasados=.. implausiveis=.. descartes=.. falhas=.. pilha_livre=..
inclinacao  ciclos=.. atrasados=.. transicoes=.. descartes=.. falhas=.. pilha_livre=..
assistencia ciclos=.. atrasados=.. eventos=.. botao=.. falhas=.. pilha_livre=..
telemetria  ciclos=.. atrasados=.. linhas=.. descartadas=.. falhas=.. pilha_livre=..
isr_perdidos=.. heap_livre=.. heap_minimo=..
```

- `atrasados`: ciclos em que o instante previsto já havia passado.
- `descartes` / `descartadas`: envios não realizados por fila cheia ou linha de telemetria maior que o buffer.
- `falhas`: erros de sensor, atuador ou `bike_state`.
- `pilha_livre`: menor sobra de pilha observada, em bytes.
- `isr_perdidos`: eventos de freio e botão descartados pelas ISRs por fila cheia.
- `heap_livre`, `heap_minimo`: *heap* livre atual e mínimo desde a partida, em bytes.

Em operação normal, `atrasados`, `descartes`, `descartadas`, `falhas` e `isr_perdidos` permanecem nulos e `heap_livre` permanece estável entre relatórios, pois nenhum componente aloca memória dinamicamente em laço.

### 5.7 Sensores

- **ISRs**: o freio e o botão interrompem em qualquer borda; o Hall, na borda configurada (`BIKE_HALL_BORDA_DESCIDA`, padrão descida). Cada ISR aceita uma borda somente se tiver decorrido a janela anti-ressalto desde a última aceita (`BIKE_FREIO_DEBOUNCE_MS` e `BIKE_BOTAO_DEBOUNCE_MS`, padrão 20 ms; `BIKE_HALL_DEBOUNCE_MS`, padrão 10 ms). As ISRs não bloqueiam e não registram log.
- **Temperatura**: ADC1 em modo *oneshot*, atenuação de 12 dB (NTC) ou 2,5 dB (LM35), calibração *line fitting* (Vref padrão de 1100 mV se os eFuses não estiverem gravados) e média de `BIKE_NTC_AMOSTRAS` conversões (padrão 16). O pino deve pertencer ao ADC1 (GPIO 32 a 39); um pino do ADC2 faz `sensors_init` falhar.
- **Validação**: tensão fora de [250; 3100] mV (`SENS_ADC_MV_MIN_VALIDO`, `SENS_ADC_MV_MAX_VALIDO`) ou temperatura calculada fora de [-40; 125] °C resultam em `ESP_ERR_INVALID_RESPONSE`. O mínimo de 250 mV foi fixado acima dos cerca de 142 mV medidos com o pino em aberto. A janela é única para os dois sensores: com o LM35 (10 mV/°C), temperaturas abaixo de 25 °C são rejeitadas como leitura inválida; com o NTC e os parâmetros padrão, a menor temperatura mensurável é cerca de -22 °C.
- **NTC**: resistência pelo divisor (posição definida por `BIKE_NTC_NO_LADO_ALTO`) e modelo Beta `1/T = 1/T0 + ln(R/R0)/Beta`, com T em kelvin, mais o offset `BIKE_NTC_OFFSET_DECI_C / 10`.

---

## 6. Pré-requisitos e configuração após o `git clone`

### 6.1 Material

- ESP32 DevKitC de 38 pinos (WROOM-32) e cabo USB com linhas de dados.
- Módulos: KY-019 (relé), KY-016 (LED RGB), KY-012 (*buzzer* ativo), KY-004 × 2 (freio e botão), KY-003 (Hall) e ímã, KY-020 ou módulo de chave de bolinha (inclinação), KY-013 / KY-028 (NTC) ou LM35.
- Resistor de 1 MΩ e capacitor de 100 nF para a entrada do sensor de temperatura; multímetro, protoboard e jumpers.

### 6.2 Ambiente

ESP-IDF **v6.1.1** instalado e com o ambiente exportado:

- **Windows**: abrir o terminal do ESP-IDF (*ESP-IDF PowerShell* ou *ESP-IDF CMD*), criado pelo instalador.
- **Linux e macOS**: `. $HOME/esp/esp-idf/export.sh` (ajustar o caminho da instalação).

### 6.3 Compilação e gravação do firmware

Na raiz do repositório:

```sh
idf.py set-target esp32          # somente na primeira vez (cria o sdkconfig)
idf.py menuconfig                # ajustar pinos e polaridades (seção 6.5)
idf.py build
idf.py -p <porta> flash monitor  # por exemplo, COM3 no Windows ou /dev/ttyUSB0 no Linux
```

No monitor, a linha de telemetria pode ser isolada filtrando por `TEL`; o bloco de diagnóstico, por `diag`. `Ctrl+]` encerra o monitor.

### 6.4 `sdkconfig` e `build/`

- `sdkconfig`, `sdkconfig.old` e `build/` **não são versionados** (`.gitignore`). Cada projeto (raiz e cada `test_apps/`) gera os seus no primeiro `set-target` ou `build`.
- O `sdkconfig` guarda os valores escolhidos. Valores já gravados **não são substituídos** quando um `default` do Kconfig muda. Apagar o `sdkconfig` do projeto (e executar novamente `idf.py set-target esp32`) quando:
  - um `Kconfig.projbuild` tiver os valores padrão alterados (por exemplo, após `git pull`);
  - for necessário retornar a todos os padrões do projeto;
  - nos `test_apps`, sempre que o Kconfig mudar, para que o `sdkconfig.defaults` seja reaplicado.
- O firmware supõe o tique do FreeRTOS a 100 Hz (`CONFIG_FREERTOS_HZ`, padrão do ESP-IDF); os períodos são conferidos contra o tique por `_Static_assert`.

### 6.5 Configuração da bancada validada

**Os valores padrão do Kconfig são os do projeto, e não os da bancada.** A bancada validada usa módulos com polaridades diferentes dos padrões e exige os ajustes abaixo no `idf.py menuconfig` (raiz e, para os testes, os `test_apps` do `actuators`, do `sensors` e do `tasks`):

| Elemento da bancada | Ajuste no menuconfig | Padrão do projeto |
|---|---|---|
| Relé ativo-baixo | `E-Bike: Atuadores → Rele do carregador`: **desmarcar** `BIKE_RELE_ATIVO_ALTO` | marcado (ativo-alto) |
| LED RGB de ânodo comum | `E-Bike: Atuadores → Motor simulado (PWM)`: **marcar** `BIKE_MOTOR_PWM_INVERTIDO` | desmarcado (cátodo comum) |
| Freio ativo-baixo com pull-up interno | `E-Bike: Sensores → Freio`: **desmarcar** `BIKE_FREIO_ATIVO_ALTO` e **marcar** `BIKE_FREIO_PULLUP_INTERNO` | ativo-alto, sem pull-up |
| Botão ativo-baixo com pull-up interno | `E-Bike: Sensores → Botao de assistencia`: **desmarcar** `BIKE_BOTAO_ATIVO_ALTO` e **marcar** `BIKE_BOTAO_PULLUP_INTERNO` | ativo-alto, sem pull-up |
| Módulo de inclinação com chave de bolinha, ativo-alto | `E-Bike: Sensores → Inclinacao`: manter `BIKE_INCLINACAO_ATIVO_ALTO` marcado | marcado |
| Sensor de temperatura | `E-Bike: Sensores → Temperatura`: escolher NTC ou LM35 em `BIKE_TEMP_SENSOR` e conferir `BIKE_NTC_NO_LADO_ALTO` com o teste `[lab]` de aquecimento | NTC no lado alto |
| Proteção térmica | `E-Bike: Tasks → Assistencia`: manter `BIKE_TEMP_PROTECAO` marcado com o sensor ligado; desmarcar somente sem sensor | marcado |

Ligação do sensor de temperatura na bancada: resistor de **1 MΩ** e capacitor de **100 nF** entre o sinal e o GND. O resistor leva o pino a 0 V quando o sensor está desconectado, de modo que a tensão fica abaixo de 250 mV e a leitura é rejeitada (regra 6); sem ele, o pino flutuante pode produzir uma tensão plausível. O capacitor reduz o ruído na entrada do ADC.

Com `BIKE_TEMP_PROTECAO` marcado e sem sensor de temperatura, a Task Assistência registra `sensor de temperatura invalido (motor 0%)` e o motor permanece bloqueado: trata-se do comportamento seguro, e não de defeito. A mensagem de partida indica o estado da proteção: `e-bike: pronta (assistencia com protecao termica)` ou `e-bike: pronta (assistencia SEM protecao termica (bancada))`.

### 6.6 Opções de configuração

Tabela obtida dos quatro `Kconfig.projbuild`. Todos os menus aparecem no nível superior do `idf.py menuconfig`. O firmware da raiz exibe todos; o `test_apps` do `actuators` exibe somente "E-Bike: Atuadores"; o do `sensors`, somente "E-Bike: Sensores"; o do `tasks`, "E-Bike: Atuadores", "E-Bike: Sensores" e "E-Bike: Tasks"; o do `bike_state`, nenhum.

| Símbolo (`CONFIG_` + ) | Tipo | Padrão | Faixa | Caminho no menuconfig | Significado |
|---|---|---|---|---|---|
| `BIKE_DIAGNOSTICO_PERIODO_S` | int | 10 | 0 a 3600 | E-Bike: Aplicacao → Diagnostico | Intervalo do bloco `diag`, em s; 0 desliga o diagnóstico e `app_main` retorna. |
| `BIKE_GPIO_RELE_CARREGADOR` | int | 23 | 0 a 33 | E-Bike: Atuadores → Rele do carregador | GPIO de saída do relé do carregador. |
| `BIKE_RELE_ATIVO_ALTO` | bool | y | — | E-Bike: Atuadores → Rele do carregador | Relé fecha com nível alto; desmarcar para módulo ativo-baixo. |
| `BIKE_GPIO_MOTOR_PWM` | int | 22 | 0 a 33 | E-Bike: Atuadores → Motor simulado (PWM) | GPIO do PWM do motor (LEDC, canal 0). |
| `BIKE_MOTOR_PWM_INVERTIDO` | bool | n | — | E-Bike: Atuadores → Motor simulado (PWM) | Inverte a saída PWM (LED de ânodo comum); 0 % mantém o LED apagado em ambos os casos. |
| `BIKE_MOTOR_PWM_FREQ_HZ` | int | 5000 | 100 a 40000 | E-Bike: Atuadores → Motor simulado (PWM) | Frequência do PWM, em Hz, com resolução fixa de 10 bits. |
| `BIKE_GPIO_ALERTA` | int | 21 | 0 a 33 | E-Bike: Atuadores → Alerta local | GPIO do *buzzer* (soa com nível alto). |
| `BIKE_GPIO_INCLINACAO` | int | 33 | 0 a 39 | E-Bike: Sensores → Inclinacao | GPIO de entrada do sensor de inclinação. |
| `BIKE_INCLINACAO_ATIVO_ALTO` | bool | y | — | E-Bike: Sensores → Inclinacao | Nível alto indica bicicleta inclinada. |
| `BIKE_INCLINACAO_PULLUP_INTERNO` | bool | n | — | E-Bike: Sensores → Inclinacao | Pull-up interno no pino da inclinação (sem efeito nos GPIO 34 a 39). |
| `BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO` | int | 3 | 1 a 20 | E-Bike: Sensores → Inclinacao | Leituras iguais e consecutivas (a cada 200 ms) para confirmar a mudança. |
| `BIKE_GPIO_NTC_ADC` | int | 34 | 32 a 39 | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | GPIO do ADC1 do sensor de temperatura. |
| `BIKE_TEMP_SENSOR` (`BIKE_TEMP_SENSOR_NTC` / `BIKE_TEMP_SENSOR_LM35`) | choice | `BIKE_TEMP_SENSOR_NTC` | — | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | Tipo do sensor: NTC em divisor ou LM35. |
| `BIKE_NTC_NO_LADO_ALTO` | bool | y | — | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | NTC entre VCC e a saída do divisor (tensão sobe com a temperatura). Somente NTC. |
| `BIKE_NTC_AMOSTRAS` | int | 16 | 1 a 64 | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | Conversões do ADC por leitura (média). NTC e LM35. |
| `BIKE_NTC_VCC_MV` | int | 3300 | 3000 a 3600 | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | Tensão de alimentação do divisor, em mV. Somente NTC. |
| `BIKE_NTC_R_FIXO_OHMS` | int | 10000 | 100 a 1000000 | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | Resistor fixo do divisor, em Ω. Somente NTC. |
| `BIKE_NTC_R0_OHMS` | int | 10000 | 100 a 1000000 | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | Resistência do NTC a T0, em Ω. Somente NTC. |
| `BIKE_NTC_T0_C` | int | 25 | 0 a 50 | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | Temperatura de referência T0, em °C. Somente NTC. |
| `BIKE_NTC_BETA` | int | 3950 | 1000 a 10000 | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | Constante Beta do termistor, em K. Somente NTC. |
| `BIKE_NTC_OFFSET_DECI_C` | int | 0 | -200 a 200 | E-Bike: Sensores → Temperatura (termistor NTC ou LM35) | Correção somada à temperatura, em décimos de °C. NTC e LM35. |
| `BIKE_GPIO_FREIO` | int | 27 | 0 a 39 | E-Bike: Sensores → Freio | GPIO do freio, com interrupção em qualquer borda. |
| `BIKE_FREIO_ATIVO_ALTO` | bool | y | — | E-Bike: Sensores → Freio | Nível alto indica freio acionado. |
| `BIKE_FREIO_PULLUP_INTERNO` | bool | n | — | E-Bike: Sensores → Freio | Pull-up interno no pino do freio. |
| `BIKE_FREIO_DEBOUNCE_MS` | int | 20 | 1 a 200 | E-Bike: Sensores → Freio | Janela anti-ruído da ISR do freio, em ms; define também `FREIO_ASSENTAR_MS` (+5 ms). |
| `BIKE_GPIO_BOTAO_ASSIST` | int | 25 | 0 a 39 | E-Bike: Sensores → Botao de assistencia | GPIO do botão de assistência. |
| `BIKE_BOTAO_ATIVO_ALTO` | bool | y | — | E-Bike: Sensores → Botao de assistencia | Nível alto indica botão pressionado. |
| `BIKE_BOTAO_PULLUP_INTERNO` | bool | n | — | E-Bike: Sensores → Botao de assistencia | Pull-up interno no pino do botão. |
| `BIKE_BOTAO_DEBOUNCE_MS` | int | 20 | 1 a 200 | E-Bike: Sensores → Botao de assistencia | Janela anti-ruído da ISR do botão, em ms (afeta apenas a contagem de eventos). |
| `BIKE_GPIO_HALL` | int | 26 | 0 a 39 | E-Bike: Sensores → Sensor Hall da roda | GPIO do sensor Hall. |
| `BIKE_HALL_BORDA_DESCIDA` | bool | y | — | E-Bike: Sensores → Sensor Hall da roda | Pulso contado na borda de descida; desmarcado, na de subida. |
| `BIKE_HALL_PULLUP_INTERNO` | bool | n | — | E-Bike: Sensores → Sensor Hall da roda | Pull-up interno no pino do Hall. |
| `BIKE_HALL_DEBOUNCE_MS` | int | 10 | 1 a 100 | E-Bike: Sensores → Sensor Hall da roda | Intervalo mínimo entre pulsos aceitos, em ms. |
| `BIKE_RODA_JANELA_AMOSTRAS` | int | 4 | 1 a 16 | E-Bike: Tasks → Roda | Coletas na janela móvel da velocidade (cerca de N × 500 ms). |
| `BIKE_RODA_CIRCUNFERENCIA_MM` | int | 2100 | 500 a 3000 | E-Bike: Tasks → Roda | Circunferência da roda, em mm. |
| `BIKE_RODA_PULSOS_POR_VOLTA` | int | 1 | 1 a 32 | E-Bike: Tasks → Roda | Ímãs na roda (pulsos por volta). |
| `BIKE_ASSIST_PASSO_SUBIDA_PCT` | int | 5 | 1 a 100 | E-Bike: Tasks → Assistencia | Incremento máximo do duty por ciclo de 50 ms, em %. |
| `BIKE_ASSIST_PASSO_DESCIDA_PCT` | int | 10 | 1 a 100 | E-Bike: Tasks → Assistencia | Decremento máximo do duty por ciclo nas regras 8 e 10, em %. |
| `BIKE_ASSIST_DUTY_ALVO_PCT` | int | 60 | 1 a 100 | E-Bike: Tasks → Assistencia | Duty do motor com a assistência ativa (regra 9), em %. |
| `BIKE_ASSIST_VEL_LIMITE_KMH` | int | 25 | 5 a 60 | E-Bike: Tasks → Assistencia | Velocidade a partir da qual a assistência é reduzida a zero (regra 8), em km/h. |
| `BIKE_ASSIST_VEL_HISTERESE_KMH` | int | 2 | 1 a 10 | E-Bike: Tasks → Assistencia | A assistência volta com velocidade menor ou igual a limite − histerese, em km/h. |
| `BIKE_TEMP_PROTECAO` | bool | y | — | E-Bike: Tasks → Assistencia | Habilita as regras 5 (temperatura alta) e 6 (sensor inválido). |
| `BIKE_TEMP_LIMITE_C` | int | 70 | 30 a 120 | E-Bike: Tasks → Assistencia | Temperatura de corte do motor, em °C. |
| `BIKE_TEMP_RETOMADA_C` | int | 60 | 20 a 110 | E-Bike: Tasks → Assistencia | Temperatura de liberação do bloqueio térmico, em °C; deve ser menor que o limite. |

Nenhuma opção possui `depends on` ou `select`. Pinos repetidos entre quaisquer dois elementos impedem a compilação (`_Static_assert` em `actuators.c`, `sensors.c`, `sensors_irq.c` e `main.c`).

---

## 7. Pinos e ligação

### 7.1 Mapa de GPIO (padrões do menuconfig)

| GPIO | Função | Direção | Módulo | Símbolo |
|---|---|---|---|---|
| 23 | Relé do carregador | saída | KY-019 | `BIKE_GPIO_RELE_CARREGADOR` |
| 22 | Motor simulado (PWM, LEDC canal 0) | saída | KY-016, canal verde | `BIKE_GPIO_MOTOR_PWM` |
| 21 | Alerta local | saída | KY-012 | `BIKE_GPIO_ALERTA` |
| 27 | Freio (interrupção em qualquer borda) | entrada | KY-004 | `BIKE_GPIO_FREIO` |
| 25 | Botão de assistência (interrupção em qualquer borda) | entrada | KY-004 | `BIKE_GPIO_BOTAO_ASSIST` |
| 26 | Hall da roda (interrupção na borda configurada) | entrada | KY-003 | `BIKE_GPIO_HALL` |
| 33 | Inclinação (consulta periódica) | entrada | KY-020 / chave de bolinha | `BIKE_GPIO_INCLINACAO` |
| 34 | Temperatura (ADC1) | entrada analógica | KY-013 / KY-028 ou LM35 | `BIKE_GPIO_NTC_ADC` |

### 7.2 Regras de segurança elétrica

- **Nenhum GPIO a 5 V.** Os pinos do ESP32 operam a 3,3 V. Módulos alimentados a 5 V (por exemplo, o LM35 ou a bobina do relé) não podem aplicar 5 V a um pino de entrada.
- **GND comum** entre a placa e todos os módulos, inclusive os alimentados por fonte externa.
- **Pinos a evitar**: 0, 2, 5, 12 e 15 (*strapping*, afetam a partida); 6 a 11 (memória *flash*); 1 e 3 (console serial); 34 a 39 como saída (somente entrada, sem pull-up interno). As faixas do Kconfig impedem saídas nos GPIO 34 a 39, mas não impedem a escolha dos demais pinos desta lista.
- O sensor de temperatura deve usar um pino do ADC1 (32 a 39): o ADC2 é compartilhado com o Wi-Fi.
- O relé não deve comutar carga real durante os testes.

### 7.3 Configuração validada na bancada

- Relé KY-019 ativo-baixo, alimentado a 5 V por módulo de alimentação externo (HW-131), com o sinal de comando em 3,3 V.
- Freio e botão (KY-004) ativo-baixo, com pull-up interno.
- Inclinação por módulo de chave de bolinha, ativo-alto.
- LED RGB de ânodo comum para o motor.
- NTC com resistor de 1 MΩ e capacitor de 100 nF entre o sinal e o GND.

Os ajustes de menuconfig correspondentes estão na seção 6.5.

---

## 8. Testes

### 8.1 Execução

Cada componente tem um projeto de teste Unity próprio. `idf.py` deve ser executado **sempre dentro** de `components/<nome>/test_apps`:

```sh
cd components/<nome>/test_apps
idf.py set-target esp32          # somente na primeira vez, ou após apagar o sdkconfig
idf.py menuconfig                # polaridades da bancada (seção 6.5), quando aplicável
idf.py build
idf.py -p <porta> flash monitor
```

No monitor, a tecla Enter exibe o menu do Unity, que aceita: a etiqueta de um grupo (por exemplo, `[logica]`, `[hw]`, `[irq]`, `[integ]`, `[lab]`, `[task_freio]`), `*` para todos, o índice de um teste ou o nome de um teste entre aspas.

### 8.2 Etiquetas

| Etiqueta | Significado |
|---|---|
| `[logica]` | Funções puras; sem hardware além da placa. |
| `[hw]` | Driver com a placa; não exigem sensores conectados. |
| `[irq]` | Interrupções reais acionadas por laço de retorno (o teste escreve no pino configurado como entrada e saída). |
| `[integ]` | Integração: a task em execução com filas, `bike_state`, atuadores e sensores reais, com pinos em laço de retorno. |
| `[lab]` | Exigem os módulos reais conectados e interação humana; servem para validar polaridade, fiação e calibração. |

Cada teste também carrega a etiqueta do módulo: `[bike_state]`, `[actuators]`, `[sensors]`, `[task_freio]`, `[task_roda]`, `[task_inclinacao]`, `[task_assistencia]`, `[task_telemetria]`.

### 8.3 Contagem de testes (contada nos `TEST_CASE` do código)

| Componente | Arquivo | `[logica]` | `[hw]` | `[irq]` | `[integ]` | `[lab]` | Total |
|---|---|---|---|---|---|---|---|
| `bike_state` | `test_bike_state.c` | — | — | — | — | — | 29 (todos `[bike_state]`) |
| `actuators` | `test_actuators.c` | 16 | 19 | — | — | — | 35 |
| `sensors` | `test_sensors.c` | 38 | 8 | — | — | 6 | 52 |
| `sensors` | `test_sensors_irq.c` | 6 | — | 17 | — | 4 | 27 |
| `tasks` | `test_task_freio.c` | 8 | 7 | — | 12 | — | 27 |
| `tasks` | `test_task_roda.c` | 14 | 9 | — | 11 | — | 34 |
| `tasks` | `test_task_inclinacao.c` | 4 | 9 | — | 11 | — | 24 |
| `tasks` | `test_task_assistencia.c` | 25 | 14 | — | 19 | — | 58 |
| `tasks` | `test_task_telemetria.c` | 16 | 9 | — | 12 | — | 37 |
| **Total** | | **127** | **75** | **17** | **65** | **10** | **323** |

Por componente: `bike_state` 29, `actuators` 35, `sensors` 79, `tasks` 180.

### 8.4 Precondições de hardware

- `bike_state`: apenas a placa.
- `actuators`: apenas a placa; os módulos do relé, do motor e do alerta podem permanecer conectados (o relé comuta, o *buzzer* soa e o LED acende), mas o relé não deve estar ligado a carga real. Os testes usam a polaridade configurada e, por isso, não detectam uma polaridade incorreta no menuconfig.
- `sensors`, grupo `[irq]`: **desconectar os módulos dos GPIO 25, 26 e 27** (botão, Hall e freio): o teste aplica tensão nesses pinos.
- `sensors`, grupo `[hw]`: se o módulo de inclinação estiver conectado, deve permanecer imóvel.
- `tasks` (todos os grupos, pela fixture comum): **desconectar os módulos dos GPIO 25, 26, 27 e 33** (botão, Hall, freio e inclinação), configurados em laço de retorno; a carga do relé e do motor também deve ser desconectada.
- Grupo `[lab]`: **só passa com os módulos reais conectados** (inclinação no GPIO 33, temperatura no GPIO 34, freio, botão e Hall), sem laço de retorno. Deve ser executado isoladamente por etiqueta, e não com `*`.

---

## 9. Roteiro de teste em bancada

Firmware da raiz gravado, bancada configurada conforme a seção 6.5, monitor aberto. As mensagens abaixo são as emitidas pelo código; os valores numéricos dependem da bancada.

1. **Partida.** Ligar a placa sem acionar nada. O log mostra, nesta ordem:
   `main: e-bike: iniciando`; `bike_state: inicializado (sizeof estado = ... bytes)`; `actuators: inicializado: rele=GPIO23 (ativo baixo), motor=GPIO22 @ 5000 Hz, alerta=GPIO21`; `sensors: inicializado: inclinacao=GPIO33 (ativo alto), NTC=GPIO34 (ADC1 canal ...), 16 amostras`; `sensors_irq: inicializado: freio=GPIO27 botao=GPIO25 hall=GPIO26 (janelas 20/20/10 ms)`; as linhas `iniciada (...)` das cinco tasks; `main: e-bike: pronta (assistencia com protecao termica)`.
   Esperado: relé aberto, LED do motor apagado, `assist=0`, `duty=0`, `temp` próximo da temperatura ambiente. A Task Assistência registra `botao solto (motor 0%)`.
2. **Assistência.** Manter o botão pressionado: `assistindo (motor 5%)`; `duty` sobe em rampa até 60 em cerca de 0,6 s; `botao=1`, `assist=1`. Soltar: `botao solto (motor ...%)` e descida em rampa até 0 em cerca de 0,3 s.
3. **Corte pelo freio e rearme.** Com o botão pressionado e o motor ligado, acionar o freio: `freio ACIONADO (...)` e `freio (motor 0%)`; o motor apaga imediatamente, `freio=1`, `frenagens` incrementa. Soltar o freio mantendo o botão: `freio solto` e `aguardando soltar o botao (motor 0%)`; o motor não religa. Soltar e pressionar o botão: a assistência volta em rampa.
4. **Velocidade.** Passar o ímã pelo Hall cerca de uma vez por segundo: `pulsos` aumenta e `vel` estabiliza perto de 7,6 km/h (roda de 2100 mm, um ímã). Interrompida a passagem, `vel` cai a 0 em cerca de 2 s.
5. **Recuperação de energia.** Com `vel` de pelo menos 5 km/h, acionar o freio: `carregador LIGADO`, `carreg=1`. Soltar o freio, ou deixar a velocidade cair abaixo de 5 km/h: `carregador desligado`, `carreg=0`. Com velocidade inferior a 5 km/h, o freio não liga o relé.
6. **Inclinação.** Inclinar o sensor: após cerca de 0,6 s, `inclinacao PERIGOSA` e `incl=1`; com o botão pressionado, `inclinacao perigosa (motor 0%)` e o *buzzer* soa. Retornar à posição normal: `inclinacao normal`, `incl=0`.
7. **Temperatura.** Desconectar o sensor de temperatura (com o resistor de 1 MΩ presente): após cerca de 3 s, `sensor de temperatura invalido (motor 0%)`; o *buzzer* soa e o motor não liga. Reconectar e soltar o botão para rearmar.
8. **Diagnóstico.** Aguardar pelo menos 30 s em repouso e conferir os blocos `diag`: `atrasados=0`, `descartes=0`, `descartadas=0`, `falhas=0`, `isr_perdidos=0` e `heap_livre` constante.
9. **Limites (ajustes temporários no menuconfig).** Reduzir `BIKE_ASSIST_VEL_LIMITE_KMH` para 5 km/h e passar o ímã rapidamente com o botão pressionado: `velocidade acima do limite (motor ...%)` e descida em rampa. Ajustar `BIKE_TEMP_LIMITE_C` e `BIKE_TEMP_RETOMADA_C` para valores próximos da temperatura ambiente e aquecer o sensor com os dedos: `temperatura alta (motor 0%)` e *buzzer*; o motor só volta abaixo da retomada e após o rearme. Restaurar os valores ao final.

---

## 10. Mapa de requisitos do plano de curso

Números de linha obtidos por busca no código no momento da redação deste documento; alterações posteriores nos arquivos podem deslocá-los.

| Requisito | Arquivo:linha | Símbolo | Observação |
|---|---|---|---|
| Tarefas | `components/tasks/task_freio.c:520` | `xTaskCreateStatic(task_freio, ...)` | criação estática |
| Tarefas | `components/tasks/task_roda.c:614` | `xTaskCreateStatic(task_roda, ...)` | |
| Tarefas | `components/tasks/task_inclinacao.c:410` | `xTaskCreateStatic(task_inclinacao, ...)` | |
| Tarefas | `components/tasks/task_assistencia.c:884` | `xTaskCreateStatic(task_assistencia, ...)` | |
| Tarefas | `components/tasks/task_telemetria.c:495` | `xTaskCreateStatic(task_telemetria, ...)` | |
| Tarefas (prioridades) | `components/tasks/include/tasks_config.h:58` a `:62` | `PRIO_FREIO` ... `PRIO_TELEMETRIA` | 4, 3, 3, 2, 1 |
| Filas (criação) | `main/main.c:439`, `:441`, `:443`, `:445` | `xQueueCreateStatic` | `q_isr_freio`, `q_isr_botao`, `q_eventos`, `q_telemetria` |
| Filas (envio da ISR) | `components/sensors/sensors_irq.c:304` | `xQueueSendFromISR` | com `portYIELD_FROM_ISR` na linha 309 |
| Filas (envio sem bloqueio) | `components/tasks/task_freio.c:280`; `task_inclinacao.c:239`; `task_roda.c:539` | `xQueueSend(..., 0)` | descartes contados |
| Filas (recepção) | `components/tasks/task_freio.c:434`; `task_assistencia.c:754`; `task_telemetria.c:395` | `xQueueReceive` | |
| Mutex | `components/bike_state/bike_state.c:271` | `xSemaphoreCreateMutexStatic` | |
| Mutex (tomada com prazo) | `components/bike_state/bike_state.c:154`, `:160` | `lock`, `xSemaphoreTake(s_mutex, TIMEOUT_TICKS)` | `BIKE_STATE_TIMEOUT_MS` = 20 ms (`bike_state.h:69`) |
| Semáforos | `components/tasks/task_freio.c:515` | `xSemaphoreCreateBinaryStatic` (`s_sem_fim`) | idem em `task_roda.c:610`, `task_inclinacao.c:406`, `task_assistencia.c:880`, `task_telemetria.c:491` |
| Semáforos (sinal e espera) | `components/tasks/task_freio.c:454`, `:576` | `xSemaphoreGive(s_sem_fim)`, `xSemaphoreTake(s_sem_fim, prazo)` | término cooperativo da task |
| Seções críticas | `components/sensors/sensors_irq.c:176`, `:342`, `:643` | `s_mux`, `portENTER_CRITICAL_ISR`, `sensors_hall_pulsos_coletar` | `portMUX` entre ISR e task |
| Temporização (período fixo) | `components/tasks/task_roda.c:483`; `task_inclinacao.c:300`; `task_telemetria.c:385` | `xTaskDelayUntil` | 500, 200 e 1000 ms |
| Temporização (espera com prazo) | `components/tasks/task_freio.c:434`; `task_assistencia.c:754` | `xQueueReceive` com timeout | 100 ms e prazo até o ciclo de 50 ms |
| Temporização (assentamento) | `components/tasks/task_freio.c:446` | `vTaskDelay(MS_PARA_TICKS_CEIL(FREIO_ASSENTAR_MS))` | |
| Temporização (diagnóstico) | `main/main.c:524` | `vTaskDelay` | período relativo |
| Interrupções (ISRs) | `components/sensors/sensors_irq.c:281`, `:334` | `isr_entrada_digital`, `isr_hall` | |
| Interrupções (instalação) | `components/sensors/sensors_irq.c:478`, `:488` a `:490`, `:495` a `:497` | `gpio_install_isr_service`, `gpio_isr_handler_add`, `gpio_set_intr_type` | interrupções armadas por último |
| Interrupções (anti-ressalto) | `components/sensors/sensors_irq.c:234` | `sensors_janela_aceita` | |
| PWM | `components/actuators/actuators.c:377`, `:393` | `ledc_timer_config`, `ledc_channel_config` | 10 bits |
| PWM (duty) | `components/actuators/actuators.c:579`, `:582` | `ledc_set_duty`, `ledc_update_duty` | |
| PWM (rampa por software) | `components/actuators/actuators.c:242`; `components/tasks/task_assistencia.c:650` | `actuators_rampa_proximo_passo` | |
| ADC | `components/sensors/sensors.c:568`, `:574`, `:587` | `adc_oneshot_new_unit`, `adc_oneshot_config_channel`, `adc_cali_create_scheme_line_fitting` | ADC1 *oneshot* com calibração |
| ADC (leitura e média) | `components/sensors/sensors.c:740`, `:746` | `adc_oneshot_read`, `adc_cali_raw_to_voltage` | em `sensors_ntc_ler_mv` (`:725`) |
| ADC (validação e conversão) | `components/sensors/sensors.c:469`, `:313`, `:783` | `sensors_adc_mv_valido`, `sensors_ntc_resistencia_para_celsius`, `sensors_temperatura_ler` | |
| Intertravamento | `components/tasks/task_assistencia.c:256` | `assistencia_decidir` | dez regras |
| Decisão do carregador | `components/tasks/task_freio.c:188` | `task_freio_decidir` | 5 km/h (`tasks_config.h:110`) |
| Telemetria | `components/tasks/task_telemetria.c:129`, `:190`, `:198` | `telemetria_agregar`, `telemetria_formatar_linha`, `snprintf` | |
| Telemetria (escritor) | `components/tasks/task_telemetria.c:322` | `escritor_console` | UART0; escritor injetável |
| Diagnóstico | `main/main.c:346` | `imprimir_diagnostico` | pilha (`uxTaskGetStackHighWaterMark`, `task_freio.c:642`) e *heap* (`main.c:380`) |
| Tratamento de erros | `main/main.c:456` a `:514` | `ESP_ERROR_CHECK` | aborto e reinício na partida |
| Pinos em compilação | `main/main.c:183`, `:184`; `components/actuators/actuators.c:94`; `components/sensors/sensors_irq.c:95`; `components/sensors/sensors.c:104` | `PINOS_DIFERENTES`, `CONFERE_ATUADOR`, `_Static_assert` | |
| Testes | `components/*/test_apps/main/CMakeLists.txt` (bike_state:26, actuators:26, sensors:28, tasks:23) | `WHOLE_ARCHIVE` | 323 `TEST_CASE` (seção 8.3) |
| Baixo consumo (*low power*) | — | — | não implementado (seção 11) |

---

## 11. Limitações conhecidas e trabalhos futuros

Os itens abaixo descrevem o comportamento atual do código e não constituem compromisso de correção.

### 11.1 `bike_state`

- O handle `s_mutex` é lido sem proteção em `lock`; a correção depende de `bike_state_deinit` não ser chamada enquanto outra task usa a API (restrição de uso, não verificação em tempo de execução).
- O campo `atualizado_em_ms` (`uint32_t`, em ms) volta a zero após cerca de 49,7 dias de operação contínua; nenhum módulo do firmware lê esse campo.

### 11.2 `actuators`

- Em `actuators_motor_set_duty_pct`, se `ledc_update_duty` falhar depois de `ledc_set_duty`, `s_motor_pct` pode ficar desatualizado em relação ao registrador; a discrepância é corrigida na chamada bem-sucedida seguinte.
- A faixa 0 a 33 dos pinos de atuador no Kconfig aceita pinos da memória *flash* (6 a 11) e de *strapping*.
- Os padrões do Kconfig (relé ativo-alto, PWM não invertido) não coincidem com a bancada validada (seção 6.5).

### 11.3 `tasks`

- **Inclinação**: se `bike_state_set_inclinada` falhar, a escrita não é repetida; o estado confirmado já foi atualizado localmente e o `bike_state` permanece desatualizado até a transição seguinte.
- **Assistência**: se `actuators_motor_get_duty_pct` falhar, o ciclo é encerrado sem cortar o motor; falhas de leitura de temperatura não são contadas em `falhas`.
- **Assistência**: `BIKE_ASSIST_VEL_HISTERESE_KMH` maior que `BIKE_ASSIST_VEL_LIMITE_KMH` não é barrado em tempo de compilação; nessa configuração, a assistência não volta após o primeiro bloqueio por velocidade.
- **Freio**: a decisão do carregador não tem histerese de velocidade; com velocidade próxima de 5 km/h e o freio acionado, o relé pode oscilar.
- **Freio**: `task_freio_start` e `task_freio_stop` não levam o relé ao estado seguro.
- **Ciclo de vida das tasks**: `task_*_stop` com o tempo esgotado e `task_*_start` com `xTaskCreateStatic` devolvendo NULL deixam o estado interno inconsistente (`s_rodando` permanece verdadeiro).
- **Telemetria**: se o *snapshot* do `bike_state` falhar, as amostras já retiradas da fila naquele ciclo são perdidas.

### 11.4 Testes do `tasks`

- Na desmontagem da fixture (`fixture_desmontar_tudo`, `test_fixture.c`), `actuators_deinit` e `bike_state_deinit` são chamadas antes de `task_assistencia_stop`, de modo que a Task Assistência ainda pode estar em execução quando os atuadores e o estado são liberados; e a Task Inclinação só é parada depois de excluídas as filas e liberado o `bike_state`.
- O componente `main` não tem teste automatizado; é validado pelo roteiro de bancada (seção 9).

### 11.5 `main`

- O laço de diagnóstico usa `vTaskDelay` (período relativo): o tempo de impressão soma-se ao intervalo.

### 11.6 Funções não implementadas

- Modo de baixo consumo (*low power*).
- Telemetria por MQTT (a telemetria usa somente a UART do console).
- Distinção entre "temperatura sem leitura" e 0,0 °C: enquanto não houver leitura válida, a telemetria exibe `temp=0.0`.
- Registro das tasks críticas no *task watchdog*.
