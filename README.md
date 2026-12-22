  ⚠️ AVISO DE USO E CRÉDITOS
  ------------------------------------------------------------------------------
  • Uso liberado para estudos, testes pessoais e projetos próprios.
  • Vai gravar um vídeo ou postar conteúdo usando este código? 
  • Por favor, me marque no post (@rfa.eletronica) para dar os créditos :)

---

# ESP32 EFIS / PFD v7

Implementacao de um **Primary Flight Display (PFD / EFIS)** embarcado utilizando **ESP32-S3**, display **ST7789 (240x320)** e unidade inercial **MPU6050 / GY-521**.

O projeto foi demonstrado no video de apresentacao (insira aqui o link do Reels/video).

## Como Abrir e Compilar no Arduino IDE

Este projeto foi desenvolvido para ser compilado diretamente no **Arduino IDE**:

1. Baixe os arquivos e certifique-se de que `ESP32_EFIS_PFD_v7.ino` esteja dentro de uma pasta com o exatamente mesmo nome:

   ```
   ESP32_EFIS_PFD_v7/
     ESP32_EFIS_PFD_v7.ino
     README.md
   
   ```

2. Abra o arquivo `ESP32_EFIS_PFD_v7.ino` no **Arduino IDE**.

3. Instale o pacote de placas **esp32** (Espressif Systems) pelo Gerenciador de Placas e selecione o modelo **ESP32S3 Dev Module** (ou a placa ESP32-S3 correspondente).

4. Instale a biblioteca **LovyanGFX** pelo Gerenciador de Bibliotecas. As bibliotecas `Wire` e `Preferences` ja sao nativas do core ESP32.

5. Ajuste as diretivas na secao `0. CONFIGURACAO DO USUARIO`, selecione a porta serial e clique em **Carregar (Upload)**.

## Arquitetura

O firmware utiliza os dois nucleos do ESP32-S3 via FreeRTOS para desacoplar a aquisicao de dados inerciais da renderizacao grafica, compartilhando a estrutura `FlightState` de forma atomica com `portMUX_TYPE`:

* **Core 0 (`ahrsTask`, 200 Hz, prioridade 3):**

  * Leitura em burst (14 bytes) do MPU6050 via I2C a 400 kHz.

  * Auto-calibracao no boot (1,5 s / 300 amostras) e compensacao termica linear em 2 pontos salva em NVS.

  * Filtro de **Mahony adaptativo** em quaternions com rejeicao de aceleracao linear e de curva sustentada (rejeicao centripeta).

* **Core 1 (`displayTask`, \~60 FPS, prioridade 1):**

  * Renderizacao via **LovyanGFX** dividida em 10 faixas (*tiles*) de 240x32 px.

  * Envio assincrono por **SPI2 DMA** com *double-buffering* na DRAM interna (\~30,7 KB no total).

  * Gradiente atmosferico pre-calculado em LUTs RGB565 (*byte-swapped*) com aritmetica em ponto fixo **Q12** no loop de pixel.

* **Core 1 (`loop()`):**

  * Leitura de comandos de calibracao e status pela porta serial (115200 baud).

## Hardware e Pinagem

| Componente | Pino | ESP32-S3 | 
| ----- | ----- | ----- | 
| ST7789 | SCLK | GPIO 12 | 
| ST7789 | MOSI | GPIO 11 | 
| ST7789 | CS | GPIO 10 | 
| ST7789 | DC | GPIO 9 | 
| ST7789 | RST | GPIO 8 | 
| ST7789 | BL (PWM) | GPIO 7 | 
| MPU6050 | SDA | GPIO 4 | 
| MPU6050 | SCL | GPIO 5 | 

## Dependencias

* Arduino Core para ESP32

* [LovyanGFX](https://github.com/lovyan03/LovyanGFX)

* `Wire` e `Preferences` (nativas do framework ESP32)

## Configuracao

Ajuste as diretivas na secao `0. CONFIGURACAO DO USUARIO` de `ESP32_EFIS_PFD_v7.ino` antes de compilar:

* `BOARD_ORIENTATION`: `0` para placa horizontal (deitada) ou `1` para placa vertical (em pe).

* `TFT_INVERT`: `true` caso o painel IPS exija inversao de cores.

* `TFT_ROTATION`: rotacao do display (padrao `2`, modo retrato).

* `SPI_FREQ_HZ`: frequencia SPI (padrao `80000000UL`; reduza para `40000000UL` em caso de ruido nos jumpers).

## Comandos Seriais (115200 baud)

| Comando | Descricao | 
| ----- | ----- | 
| `RECAL` | Refaz a auto-calibracao rapida em RAM (1,5 s, manter imovel). | 
| `CAL_T1` | Grava ponto de calibracao a frio na NVS (5,0 s, manter imovel). | 
| `CAL_T2` | Grava ponto de calibracao a quente na NVS (5,0 s, exige Delta T >= 2,0 C em relacao a T1). | 
| `CAL_STATUS` | Exibe orientacao, temperatura, offsets, coeficientes termicos e atitude atual. | 
| `CAL_RESET` | Apaga os dados de calibracao termica salvos na NVS. | 
| `ZERO_HDG` | Zera o heading relativo atual para `000 deg`. | 
| `RESET_G` | Reseta os picos minimo e maximo registrados de fator de carga G. | 

## Observacoes Tecnicas

* Como o MPU6050 nao possui magnetometro, o **Heading** exibido e relativo (integrado a partir do giroscopio) e pode apresentar deriva lenta ao longo do tempo.

* A leitura `TEMP C` no canto superior direito corresponde a temperatura interna do silicio do MPU6050, utilizada para a compensacao termica do bias.
