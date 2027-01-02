# Cambios

Las versiones menores suben el último número (0.5.3, 0.5.4). Los cambios importantes suben el número del medio.

## 0.6.6

- **Programación EiBi de onda corta** (MENU > PANTALLA > "Stations"): muestra sobre el espectro/cascada y en la franja de info el nombre de las emisoras programadas a esa hora, según la tabla EiBi (temporada B26, válida hasta el 28/3/2027). Off por defecto; "Heard" muestra solo las que tienen señal de verdad ahora mismo (se atenúa el resto); "All" muestra todo lo programado, haya señal o no.
- **Station knob** (MENU > PANTALLA, junto a Stations): con Stations activo, cada clic del dial de sintonía salta a la siguiente emisora programada (o escuchada, con "Heard") en vez de avanzar en pasos.

## 0.6.5

- **Decodificador WWV/WWVH** (menú MODE, "WWV"; consola `dec wwv`): lee el código horario de WWV/WWVH (2.5/5/10/15/20 MHz) y lo usa como fuente de sincronización del reloj UTC, igual que ya hacían FT8 o RDS.
- **IF offset automático con el zoom de la cascada**: antes había que activarlo/desactivarlo a mano (MENU > PANTALLA). Ahora se activa solo al hacer zoom (x2/x4) y se apaga solo al volver a zoom normal (x1) — la franja muerta que produce (ancho fijo en Hz) se nota mucho más a medida que el zoom achica el span visible, así que conviene solo cuando hace falta.
- **El selector de decodificador (MENU > Decoder) se quedaba sin espacio**: la grilla de 6x3 (18 casillas) ya no alcanzaba para los 19 decodificadores que hay con WWV agregado, y la última fila quedaba tapada por la barra de botones. Ahora pagina (como ya hacen otros menús), y al volver a abrirlo aparece en la página del decodificador actual, no siempre en la primera.

## 0.6.4

- **FT8/FT4 podía fallar al arrancar** ("decoder: start failed (heap)") en radios con menos margen de memoria libre, incluso sin nada más corriendo: el pasabanda completo de búsqueda (200-3000 Hz, captura de 14s) pide ~320KB y algunos radios no llegan a tenerlos libres. Ahora, si falla, reintenta con un pasabanda más angosto (300-2600 Hz, ~300KB) antes de rendirse — cubre casi todo el tráfico real de FT8/FT4.
- **Gestión de memoria más inteligente entre funciones**: antes, solo FT8/FT4 y LRPT sabían (a mano) que podían apagar el modelo de reducción de ruido neuronal para liberar sus 47KB si los necesitaban. Ahora existe un registro general (`mem_pressure`) donde cualquier función que use mucha memoria de forma opcional se anota una sola vez, y quien necesite memoria la pide sin tener que conocer de antemano quién más podría soltarla — la base para poder agregar más "liberadores" en el futuro sin repetir este caso especial en cada sitio.

## 0.6.3

- **PGA boost** (MENU > Radio, también `pgaboost on|off` por consola): control del boost de +20 dB del códec sobre la entrada I/Q (NAU88C22 R47/R48). El chip sale de su propio reset con este boost encendido y de fábrica nunca se toca ese registro, así que de fábrica queda encendido igual; esta opción permite apagarlo si una señal fuerte satura el ADC, a costa de sensibilidad en señales débiles. El S-meter no se mueve al cambiarlo (ni con ATT) porque descuenta la ganancia del front-end a propósito, para mostrar siempre la fuerza real de la señal en la antena; la cascada sí muestra el nivel crudo, por eso ahí se nota el cambio.

## 0.6.2

- **AGC en la voz de DMR/P25/D-STAR.** Ese camino de audio se saltaba el AGC normal (se asumía que el vocoder ya entregaba un nivel parejo), pero cada repetidor/hablante le mete un nivel distinto: una llamada salía casi muda y la siguiente ensordecedora. Ahora un AGC simple (ataque rápido, liberación lenta) nivela el audio del vocoder.
- **Calibración de pantalla táctil** (SISTEMA > Touch calib.): en placas donde el panel táctil está pegado desfasado respecto a la LCD, un asistente de 2 toques (una cruz arriba-izquierda, otra abajo-derecha) corrige el desfase.
- **ATT funciona en placas sin el daughterboard HF opcional.** El ATT de GALENA solo escribía al 74HC595/PE4312 de esa placa opcional; en un clon de una sola PCB (sin esa placa) no tenía ningún efecto, aunque el protocolo que lo maneja es correcto byte a byte. Ahora ATT también reduce el gain real del tuner MSI001 (igual que ya hacían LNA/MIXER), así que atenúa de verdad exista o no la placa HF. **Si tu radio sí tiene esa placa**, ATT atenuará dos veces (el chip externo + este ajuste); no hay forma de distinguir en tiempo de ejecución qué placa tienes, así que avisa si es tu caso.
- **Vext_ON (PD9)** se pone en alto al iniciar, como hace el firmware de fábrica, para alimentar la placa HF opcional cuando sí existe.
- Pasos de sintonía 3,125/6,25/12,5 kHz para el espaciado de canales en modos digitales.
- Metadatos de frecuencia/modo embebidos en las grabaciones IQ.
- D-STAR: front-end GMSK real (antes era un esqueleto).
- GalenaFlasher: barra de progreso real durante la lectura/escritura del firmware de la radio.

## 0.6.0-final: decodificador P25 fase 1

- **Voz DMR/P25 más ligera**: la síntesis del vocoder (mbelib) usa osciladores recursivos en lugar de un `cosf()` por muestra y un generador de ruido xorshift; en PC es ~1,8 veces más rápida con el mismo audio (diferencia espectral < 0,25 dB). Compilado solo en PC, no probado en la radio.
- **Búfer de audio adaptativo**: si el búfer de voz se vacía durante una llamada (hueco audible), sube el prefill 40 ms por cada vez (máximo 200 ms). El log muestra `ring dry`, `drops` y `+ms`.
- **Log de voz**: la línea `dmr voice:`/`p25 voice:` añade `gaps` (huecos reales dentro de una llamada); los `concealed` incluyen las 24 tramas del final de cada ráfaga de habla, que no se oyen.
- **P25 fase 1** (menú MODE, decodificador "P25"; consola `dec p25`): sistemas APCO P25 de fase 1 (FDMA, C4FM 4800 baudios), convencionales o troncalizados. Muestra el NAC, las llamadas (grupo y quién habla, de la señalización dentro de la voz), las concesiones de canal (talk group y frecuencia, con la tabla de canales que anuncia el propio sistema), el sistema, el RFSS y el sitio, y si la llamada es cifrada. Sintoniza el canal de control (o un canal de voz) con la frecuencia exacta; el AFC engancha hasta unos ±6 kHz de desvío.
- **Voz:** las llamadas **sin cifrar** se oyen (vocoder IMBE de mbelib, ISC, el mismo ajuste **DMR voice** de HARD: OFF desactiva la voz, cualquier otro valor la activa). Las llamadas cifradas se silencian y **no se intenta descifrarlas**: este firmware no usa claves. **Patentes:** las de IMBE son de los años 90 y, según fuentes públicas, ya caducaron en casi todos los países, pero no lo he comprobado país por país; NOTICE.md lo explica. Escuchar comunicaciones de sistemas troncalizados puede estar restringido donde vives: compruébalo tú.
- **Seguimiento de troncalizado (P25 follow, en HARD; por defecto OFF):** con el dial en el canal de control, cuando el sistema concede un canal de voz la radio se sintoniza a él durante la llamada y vuelve al canal de control cuando ya no hay voz durante 2 s. **CLEAR** salta las llamadas cifradas (la concesión lo indica o, si no, se descubre en la primera mitad de segundo de la llamada, y ese grupo no se vuelve a seguir en 5 minutos); **ALL** sigue todas. Con **un solo receptor** mientras se está en un canal de voz no se oye el canal de control: se pierden las concesiones de otros grupos en ese tiempo. Si cambias el dial a mano, ese dial pasa a ser el canal de control.
- Qué se probó: en el PC, con una grabación real de un sistema P25 de fase 1 troncalizado (varios canales de control de tres sitios y varios canales de voz). En los canales de control el 99,6 % de los bloques de señalización pasan el CRC y la tabla de canales sale bien (las frecuencias de las concesiones coinciden con los canales de la grabación); en los de voz se leen las cabeceras, las llamadas y la sincronía de cifrado. Además, pruebas con datos sintéticos de los códigos BCH(63,16), Reed-Solomon(24,12), (24,16) y (36,20), y de la lógica de seguimiento. Los errores de bit por trama de voz son del orden de 1, lo que indica que las tramas IMBE se extraen bien. **La voz sin cifrar no se ha podido comprobar:** todas las llamadas de la grabación eran cifradas. **Nada de esto se ha probado todavía en la radio**, ni se ha compilado para el STM32 en esta versión.
- No hecho: fase 2 (TDMA), datos (PDU), el contenido de la cabecera HDU, filtro de grupos a seguir (por ahora CLEAR o ALL), LSM/CQPSK (simulcast). La pantalla de ajustes HARD ya está llena (20 casillas): la siguiente versión rediseña los menús.
- Los ajustes nuevos se guardan al final del registro: las configuraciones guardadas de versiones anteriores siguen valiendo.
- Prueba en el PC: `host/test_p25.c` (instrucciones en su cabecera). Para compilar `host/test_dmr` ahora hace falta añadir también `../decoders/imbe7200x4400.c`.

## 0.6.1: voz DMR

- **Voz en el decodificador DMR.** Con el decodificador DMR activo se oye la voz de **un slot** (repetidores). El ajuste **DMR voice** (menú HARD, junto a WTF gamma) elige: OFF, AUTO (el primer slot que se oiga; cambia al otro si el primero calla 0,8 s), SLOT 1 o SLOT 2. Con la voz activa se silencia el audio FM demodulado (en DMR es solo ruido digital) y se pasa por la salida lo que sale del vocoder, sin el squelch ni la reducción de ruido; el volumen es el de siempre. Las llamadas cifradas (marcadas en la cabecera) no se reproducen.
- El vocoder es **mbelib** (licencia ISC), ya incluido en el repositorio (ver NOTICE.md). **Patentes:** el códec AMBE+2 puede estar cubierto por patentes en algunos países; mbelib no da licencia de patentes. Si eso es un problema para ti, pon DMR voice en OFF (el decodificador sigue mostrando las llamadas) o no uses este binario.
- Probado en el PC con una grabación real de repetidor (color code 8): sale audio con forma de voz (energía por debajo de 3,4 kHz, como la voz AMBE) y sin recortes fuertes; los errores de bit por trama son unos 2. **No probado todavía en la radio ni escuchado**: el nivel, la calidad y la carga de CPU en el STM32 son una incógnita (estimo del orden de 10 a 15 % de la CPU del STM32 para un slot, sin medir). Si la pantalla va lenta con voz, cuéntalo en un issue.
- **Pantalla más limpia en canales de control:** los mensajes CSBK se muestran una vez por slot y tipo de mensaje cada 60 s (la consola serie sigue registrando cada mensaje distinto cada 3 s). Las llamadas, los finales de llamada y las líneas `DMR CC n` salen siempre.
- **AFC (corrección automática de frecuencia).** Antes el dial tenía que estar a menos de ±1 a 2 kHz del canal, o la mayoría de los mensajes llegaban mal (en tu log del canal de control solo el 35 % de los CSBK pasaban la comprobación). Ahora el decodificador sigue el desvío del canal y engancha hasta unos ±6 kHz; si no oye nada durante unos 3 s, barre desvíos de ±2,5, ±5 y ±7 kHz hasta enganchar (una vez enganchado espera 20 s antes de barrer, porque un repetidor calla entre llamadas). En el PC, con la grabación del canal desplazada artificialmente de −6 a +6 kHz, el número de ráfagas correctas pasa de 0 (fuera de ±2 kHz) a un 75 % o más de lo que se recibe sin desvío. La línea `dmr:` de la consola muestra `AFC +N Hz`: el canal está en el dial más ese valor.
- **Cabeceras de llamada más recuperables:** el código Reed-Solomon de la cabecera y el terminador de llamada ahora corrige un byte erróneo (antes la rechazaba). En las grabaciones del PC rescata un 3 % más de llamadas; la línea `dmr:` cuenta cuántas (`LC fixed`).
- Voz más continua: colchón de audio de 150 ms (antes 64 ms) para que no se corte cuando la pantalla o el vocoder ocupan el procesador, la cadena de voz aguanta hasta 10 ráfagas seguidas sin sincronía (antes 4, y cada corte costaba hasta 0,36 s) y las tramas perdidas se disimulan repitiendo la anterior en vez de dejar un hueco. La línea `dmr voice:` de la consola ahora muestra tramas disimuladas y lo que tarda el vocoder por trama (promedio y máximo, en microsegundos).
- Menos voz falsa: una sincronía de voz sola puede ser una coincidencia casual en ruido o en un canal de control (con tu log del canal de control a 423 MHz, sin ninguna llamada real, el vocoder decodificaba "tramas" de ruido). Ahora las tramas de la primera ráfaga se retienen hasta que la ráfaga siguiente confirma la llamada con su código EMB; si no se confirma, se descarta. En las grabaciones de canales de control del PC ya no sale ninguna trama de voz. La línea `dmr voice:` muestra cuántas cadenas empezaron y cuántas se confirmaron.
- Menos redibujado: los mensajes de control (CSBK) que se repiten solo se muestran una vez cada 30 s (antes alternaban dos mensajes y se redibujaba la pantalla cada segundo, y en tu log el anillo de I/Q se desbordaba en esos momentos).
- Se corrigió que una misma ráfaga de voz se tratara varias veces (en 0.6.0 no importaba porque solo se leían datos).
- Prueba en el PC: `host/test_dmr` con `DMR_WAV=salida.raw DMR_SLOT=1` vuelca el audio decodificado de una grabación (16 kHz, int16).

## 0.6.0: decodificador DMR

- **DMR** (menú MODE, decodificador "DMR"): muestra en pantalla qué pasa en un canal DMR: color code, slot (1 o 2, de un repetidor), grupo (TG) o radio de destino y el ID de quien habla; también los bloques de control (CSBK). Pensado para repetidores (la prueba fue con repetidores; el modo directo entre radios no se ha probado). **No decodifica la voz**: el códec (AMBE+2) tiene patentes, y esta versión solo da información de la llamada. Para escuchar el canal sigue haciendo falta otro receptor; en NFM se oye como ruido digital.
- Cómo se usa: sintoniza el canal exacto (12,5 kHz) con el decodificador DMR activo. Salen líneas como `S2 TG 50000 < 2039` (slot 2, grupo 50000, habla el ID 2039) y `S2 end` al terminar la llamada. Las IDs solo se muestran si pasan la comprobación de errores del propio DMR; con señal débil verás menos llamadas, pero no inventadas. La consola serie (`dec dmr`) escribe además la línea `dmr:` cada 5 s con contadores.
- Probado en el PC con dos grabaciones reales de repetidores (color code 8 y color code 1) y con una señal sintética. **No probado todavía en la radio.** Sintoniza con el dial a menos de ±1 kHz de la frecuencia del canal.
- Las llamadas se leen de las cabeceras y terminadores de llamada, y de la señalización dentro de la voz (así se ve quién habla aunque hayas entrado a mitad de la llamada). Si una llamada es cifrada, la consola serie lo marca (`ENCRYPTED`); el audio cifrado no se puede oír.

## 0.5.4: compresor de voz para NFM y velocidad del panorama

- **VOICE COMP** (menú AUDIO, última casilla): compresor de voz antes del AGC, solo en NFM (walkie-talkies). El AGC fija el pico de la señal, y la voz tiene picos 12 a 15 dB por encima de su nivel medio, así que quedaba baja aunque la portadora fuera excelente. El compresor baja las sílabas fuertes y recorta los picos; el AGC sube después todo. OFF, LOW, MID (por defecto) y HIGH. En pruebas en el PC con voz sintética sube el nivel medio unos 1,5 dB (LOW), 2 dB (MID) y 3 dB (HIGH) con el mismo pico; no cambia el ruido por debajo del umbral. Un valor alto distorsiona algo más.
- **Pan rate:** nuevo ajuste en HARD para elegir la velocidad del panorama en modo NORMAL: AUTO (20 fps, como antes), 10, 15, 20 o 30 fps. ECO y MAX ECO siguen más lentos. La cascada conserva su velocidad de caída con cualquier valor. Con 30 fps la pantalla puede ir justa; la línea `stat:` de la consola muestra los fotogramas dibujados y lo que tarda cada dibujado.
- Sin probar en la radio. Si la voz suena rara con MID, pásalo a LOW u OFF y cuéntalo en un issue.

## 0.5.3: relé de antena, EMI bus, DC reject y gamma de la cascada

- **Relé de antena (SW antenna):** el ajuste "SW antenna" (HARD) ahora mueve de verdad el relé de la placa. Antes GALENA no tocaba esos pines, y en las placas que tienen el relé (por ejemplo algunas Malahit DSP V5, con dos salidas de antena) la antena podía quedar sin conectar. Se manda un pulso de 10 ms a PD11 (Hi-Z) o PD8 (50 ohm), como el firmware original. La opción Hi-Z solo cuenta hasta 50 MHz; por encima el relé va a 50 ohm. En las placas sin relé no hace nada.
- **EMI bus:** nuevo ajuste en NOISE (junto a "EMI reduce"). Activado, el bus SPI de la pantalla va a 30 MHz en vez de 60 MHz: menos ruido de la pantalla en el receptor, con un redibujado algo más lento. Es lo que hace el "EMI Reduction" de la Malahit V5. Por defecto apagado.
- **DC reject:** nuevo ajuste en HARD. Oculta el pico de continua del tuner en el espectro y la cascada (como el "DC reject" de la Malahit V5). Por defecto apagado.
- **Pantalla más fluida:** el panorama pasa de 10 a 20 fotogramas por segundo en modo de energía NORMAL (ECO y MAX ECO no cambian). La traza del espectro se mueve en cada fotograma; la cascada añade filas al mismo ritmo de antes (el ajuste "WTF delay" sigue igual). La línea `stat:` de la consola muestra ahora los fotogramas del panorama y el tiempo que tarda el dibujado de la pantalla, para ver qué limita la velocidad.
- **Cascada:** nuevo ajuste "WTF gamma" en HARD (5 a 20, por defecto 10 = lineal). Por debajo de 10 resalta las señales débiles; por encima oscurece el ruido.
- Aún sin probar en una placa con relé: si cambia algo en tu radio, cuéntalo en un issue.

## 0.5.2: rango de la batería

- El indicador de batería usa ahora una recta de 3,40 V (0 %) a 4,25 V (100 %). Antes, con 3,80 V la radio marcaba 40 % y avisaba de batería baja demasiado pronto; ahora marca 47 %.
- Los avisos de batería baja (15 % y 5 %) quedan en 3,53 V y 3,44 V.
- Con la carga terminada el indicador marca 100 %.

## 0.5.1: lectura de la batería estable con la CPU lenta

- **Arreglo:** con la CPU a 1/2 o 1/4 el voltaje de la batería saltaba y el icono pasaba de "cargando" a "descargada". El audio ocupaba tanto tiempo que la espera de 10 ms de la lectura del ADC se vencía y la siguiente lectura devolvía el valor de otro canal (la batería leía las perillas y al revés). La espera ahora es de 100 ms y se limpia cualquier resultado pendiente antes de cada lectura.
- Una lectura fallida de la batería conserva el último valor; se necesitan 8 seguidas para mostrar "sin lectura".
- La carga detectada solo por voltaje (sin USB) pide una subida de 90 mV mantenida 6 s, y la salida de ese modo una caída de 70 mV.
- Si las lecturas oscilan mucho, el voltaje mostrado se suaviza más.

## 0.5.0: energía y reducción de ruido neuronal

### Energía
- **Apagado real.** La pulsación larga (suspensión profunda o apagado, según *Power hold*) deja el procesador en modo Standby. El consumo cae a unos 0,4 mA; antes la radio seguía encendida y gastaba cientos de mA. Se enciende de nuevo con el botón.
- **Batería más viva.** El voltaje se mide cuatro veces por segundo y ya no se ve amortiguado.
- **Indicador de carga.** Mientras la radio está conectada a un USB activo, el icono de la batería se pone cian con un rayo, y verde cuando se llena. El aviso de batería baja se silencia durante la carga.
- La carga se deduce del USB y de la subida del voltaje, porque la placa no tiene un pin de estado. Un cargador de pared que suba el voltaje menos de 45 mV puede no detectarse.

### Reducción de ruido
- **Nuevo modelo NEURAL** en AUDIO, *NR Model*: red neuronal para voz tomada de Cooee.SDR (VK3TR), y modelo HamNoise para CW. El nivel 1 a 10 elige cuánto ruido se atenúa.
- Gasta cerca de un 27 % de la CPU y 47 KB de memoria mientras está activo.
- Al arrancar FT8/FT4 o LRPT se apaga solo, con un aviso, porque esos decodificadores necesitan la memoria.
- Consola USB: nuevo comando `nrbench` para medir su consumo de CPU.

### Otros
- Créditos y licencias de la red neuronal en `NOTICE.md` (Cooee.SDR, GPLv3; HamNoise, MIT; LibriSpeech, CC BY 4.0).
- Scripts de entrenamiento en `tools/nr_train`.

## 0.4.0
- **Mapa mundial** con arrastre y zoom con dos dedos, líneas a las estaciones recientes y bandera del país.
- **FT8 / FT4:** ventana con los últimos 50 llamados, con detalle y vista en el mapa.
- **RTTY:** mini espectro con cascada y líneas guía mark y space.
- **Decodificadores:** el tile *Decoder* del menú MODE abre un submenú.
- **LRPT:** arreglo de memoria; comandos de consola `dec lrpt`, `lrpt sim [Es/N0]` (señal Meteor sintética, sin emitir por radio) y `lrpt stop`.
- GalenaFlasher en siete idiomas.

## 0.3.1
- El logo de arranque muestra la versión.
- FFT min en su valor más bajo pasa a AUTO.

## 0.3
- Cascada más suave y nuevos iconos de audífonos y altavoz.

## 0.2
- Decodificador LRPT experimental para Meteor-M N2-3 / N2-4.
- Filtro del codificador, color de la frecuencia según la propagación y nueva pantalla principal.
