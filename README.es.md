# ShieldTuner — shield afinador digital para STM32

*[Read in English](README.md)*

Un afinador de guitarra hecho como **shield propio para la placa
NUCLEO-L452RE**: un micrófono MEMS digital capta el sonido, el STM32 lo diezma
con su filtro DFSDM, calcula una **FFT de 1024 puntos** (CMSIS-DSP), encuentra
la frecuencia fundamental y enciende dos LEDs para indicar si la cuerda está
baja, alta o afinada. Un botón recorre las seis cuerdas de la afinación
estándar.

Mi primer PCB: esquemático, ruteo y archivos de fabricación diseñados en
Fusion 360 (Eagle), como proyecto en equipo del ramo ELO301 de la UTFSM (2024).

| Cara superior | Cara inferior |
|---|---|
| ![PCB superior](docs/images/pcb-top.png) | ![PCB inferior](docs/images/pcb-bottom.png) |

*Renderizado desde los Gerber de [`hardware/gerbers/`](hardware/gerbers).*

## Cómo funciona

- **Captura**: el MP34DT05 entrega un flujo PDM de 1 bit. El periférico DFSDM
  le da el reloj (80 MHz / 40 = 2 MHz) y lo diezma con un filtro fast-sinc
  (sobremuestreo 500); el DMA llena el buffer sin usar la CPU.
- **Análisis**: FFT compleja de 1024 puntos (`arm_cfft_f32`), magnitud
  (`arm_cmplx_mag_f32`) y búsqueda del máximo (`arm_max_f32`) saltando la
  componente continua.
- **Indicación**: LED1 = baja, LED2 = alta, los dos = afinada. Las frecuencias
  detectada y de referencia también salen por el puerto serie del ST-LINK.
- **Referencia**: el botón cambia entre 82, 110, 146, 196, 246 y 329 Hz.

## Carpetas

```
firmware/            Proyecto STM32CubeIDE (.ioc de CubeMX, Core/, drivers HAL y CMSIS)
hardware/
  fusion360/         Diseño electrónico en Fusion 360 (.f3z): esquemático + placa
  gerbers/           Archivos de fabricación (RS-274X + taladros Excellon + job)
  bom/               Lista de materiales (CSV y XLSX original)
  libraries/         Librerías Eagle propias (micrófono, LED, botón)
docs/images/         Renders del PCB y pinout de la NUCLEO
```

Este orden es la plantilla que uso para proyectos de hardware: ver
[`docs/ESTRUCTURA.md`](docs/ESTRUCTURA.md).

## Compilar

1. Abrir `firmware/` en **STM32CubeIDE** (File → Import → Existing project).
2. Instalar el paquete **STM32Cube L4** (V1.18.1); el proyecto enlaza la
   librería CMSIS-DSP `arm_cortexM4lf_math` desde ahí. Si el paquete está en
   otra ruta, ajustar las rutas de include y librerías del proyecto.
3. Compilar y grabar con el ST-LINK de la placa.

Para fabricar la placa, comprimir `hardware/gerbers/` y subirlo a cualquier
fabricante de PCB (2 capas, 1,6 mm).

## Qué haría en una segunda versión

- Revisar la conversión de bin a Hz en `main.c` contra la tasa de salida del
  DFSDM (2 MHz / 500 = 4 kHz); con 1024 puntos la resolución es de unos
  3,9 Hz, así que la tolerancia de 1 Hz necesita interpolar entre bins o una
  ventana más larga.
- Ventana de Hann, interpolación parabólica del máximo y detección de la
  fundamental con *harmonic product spectrum* para no engancharse en armónicos.
- Mostrar la desviación en cents en una barra de LEDs o una pantalla.
- Hacer portable el proyecto de CubeIDE (rutas relativas a CMSIS-DSP) y compilarlo en CI.

## Licencia

[MIT](LICENSE). Los archivos HAL y CMSIS de `firmware/Drivers/` mantienen sus
licencias originales de STMicroelectronics y Arm.
