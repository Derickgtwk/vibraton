# Magnatone Vibrato: emulação de circuito (somente DSP)

Plugin de áudio (VST3, AU e Standalone) que emula o vibrato "verdadeiro" (modulação de fase) do Magnatone 213, a partir do artigo *Magnatone Vibrato Design* (Tim Robbins, 2023). Ainda não tem interface própria: o host mostra os parâmetros com a UI genérica.

## Por que JUCE

* Um único código gera VST3, AU (macOS) e Standalone. Um LV2 também é possível depois.
* A UI genérica (`GenericAudioProcessorEditor`) basta enquanto o foco é o DSP.
* O `juce::dsp::Oversampling` resolve o oversampling 2x com filtros IIR de meia banda de baixa latência (3 amostras a 48 kHz).
* Todo o DSP fica em `Source/dsp/`, sem dependência do JUCE. Ele compila sozinho, então dá para testar offline ou portar para outro framework (iPlug2, CLAP, um pedal embarcado) sem mexer no modelo.

## O que é modelado

Em vez de imitar o efeito com um LFO e uma linha de atraso, o plugin **simula o circuito** do 213 (Fig. 11 do artigo) com análise nodal, Newton-Raphson e capacitores pelo método trapezoidal. Por isso a intensidade, o formato do LFO, o trêmolo residual e a distorção saem do próprio circuito.

### 1. Oscilador LFO (`LfoCircuit.h`), rodando a cerca de 6 kHz

* Duas metades de 12AX7 em paralelo (modelo de Koren com condução de grade), placa de 270k, catodo de 1k sem bypass e grid leak de 3.3M.
* Rede de deslocamento de fase CR de 3 seções: .022 / (270k + 1M‖pot RATE), .01 / 820k e .01 / 3.3M.
* Saída por .1µF para o pot VIB INT de 1M, seguida de 47k, da chave de pedal, de dois filtros RC (330k/.0047) e de .047 + 2.2M até a grade do modulador.

### 2. Estágio de vibrato (`VibratoStage.h`), em taxa de áudio com oversampling 2x

* **Modulador de fase do sinal:** 12AU7 em cathodyne com cargas desiguais (18k na placa, 82k no catodo), grade em DC a 155 V e impedância de fonte de 150k (a placa do 12AX7 anterior). Os dois .047 pesam no catodo (≈47k‖47k em AC), o que deixa as duas fases quase equilibradas em áudio.
* **Ponte resistência-reatância de Moses:** braço C de 820 pF ligado na placa, braço R formado pelos dois varistores (via .047 no catodo).
* **Modulador do LFO:** 12AU7 em cathodyne com 47k na placa e 3k9 + 43k no catodo, grid leak de 2.2M "bootstrapped" e .0022 de placa para grade. Os varistores ficam em série entre a placa e o catodo desse tubo, e o ponto médio entre eles é a saída.
* **Varistor SiC (233BNR-32):** `I = Is·sinh(|V|/V0)^a`, ajustado aos quatro pontos nominais do artigo (0.01 mA a 32 V, 0.05 mA a 55 V, 0.1 mA a 65 V, 1 mA a 105 V). O erro fica abaixo de 3.6%. Um parâmetro controla o descasamento entre as duas peças.
* **Saída:** 470 pF até a grade do PI, que é o cathodyne com grid leak de 10M bootstrapped (≈100M). Depois vem o acoplamento de 10 nF / 470k (33 Hz) das grades das 6V6.

### Comparação com o artigo (`tests/offline_test.cpp`)

| Grandeza | Artigo | Modelo |
|---|---|---|
| Saída do LFO | 196 Vpp, 65 Vrms (Fig. 15) | 192 a 196 Vpp, 64 a 65 Vrms |
| THD do LFO | 11.5% a 12.6% | ≈ 9% |
| Vak do modulador no ciclo do LFO | ≈ 40 V na saturação, cai para ≈ 200 V no corte | 50 a 209 V |
| Fase a 1 kHz entre os extremos | ≈ 10° a 150° (140°) | 150° pico a pico (intensidade máxima) |
| Corrente do 12AU7 do sinal | ≈ 2.0 mA | 1.93 mA |
| Varistor em repouso | ≈ 55 a 65 V | ≈ 73 V (com o modelo de Koren padrão, sem calibração) |

Com intensidade máxima, uma nota de 440 Hz desvia cerca de ±11.6 Hz (≈ ±45 cents). A faixa do pot de velocidade, como o circuito foi lido, vai de 4.1 a 6.0 Hz.

## Parâmetros

| Parâmetro | Função |
|---|---|
| Velocidade (VIB RATE) | Pot de 1M em reostato, de 0 a 10 |
| Intensidade (VIB INT) | Cursor do pot de 1M, de 0 a 10 (taper linear assumido) |
| Vibrato (pedal) | A chave de pedal: aterra a entrada do filtro, então o vibrato desliga suavemente como no amp |
| Nível de entrada | Volts de pico na placa do 12AX7 para 0 dBFS. Acima de ≈ 6 Vpk o 12AU7 começa a saturar |
| Saída | Ganho final |
| Resistor de bias do modulador | O 3k9. Menor esquenta o modulador, maior esfria (o artigo sugere esse ajuste) |
| Descasamento dos varistores | Tolerância entre as duas peças (o artigo cita ±10%). Acrescenta trêmolo e vazamento do LFO |
| Tensão do ponto A | Trilho B+ do estágio. O artigo estima 300 V, e o amp clone dele usava 250 V |
| Carga do modulador | 213 original (≈100M) ou o amp de teste do artigo (0.5M), que acentua o trêmolo da Fig. 18 |

## Compilar

```bash
# Baixa o JUCE 8.0.4 automaticamente
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release

# Ou com um checkout local do JUCE
cmake -B build -DJUCE_DIR=/caminho/para/JUCE -DCMAKE_BUILD_TYPE=Release
```

* No Linux é preciso instalar `libasound2-dev libxrandr-dev libxinerama-dev libxcursor-dev libxext-dev libxcomposite-dev libfreetype-dev libgl1-mesa-dev`.
* Os binários ficam em `build/MagnatoneVibrato_artefacts/Release/`.

### Teste offline

```bash
cmake --build build --target offline_test && ./build/offline_test 96000
```

Ele imprime o ponto de operação, a frequência e a amplitude do LFO e o uso de CPU, e grava alguns `.wav` de teste com um seno de 1 kHz.

## Limitações conhecidas

* Só o estágio de vibrato é modelado. Pré-amp, tone stack, PI, 6V6, transformador e alto-falante ficam de fora: use um amp sim depois do plugin.
* O 12AU7 e o 12AX7 usam os parâmetros de Koren publicados, sem calibração com válvulas reais. Por isso o repouso dos varistores fica em ≈ 73 V em vez de 55 a 65 V.
* O taper dos pots (linear) é uma suposição. O esquema não informa.
* A fonte é ideal (sem sag nem ripple de 100/120 Hz).
* Custo de CPU: ≈ 25% de um núcleo em estéreo a 48 kHz com oversampling 2x (cada canal é um circuito completo, e o LFO é compartilhado). Fontes mono custam metade.
