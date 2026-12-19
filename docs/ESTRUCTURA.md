# Estructura estándar para proyectos de hardware

Plantilla para cada proyecto con PCB propia (placa + firmware). ShieldTuner es
el ejemplo de referencia. La idea es que cualquiera que abra el repo encuentre
lo mismo en el mismo lugar, y que se pueda fabricar y compilar sin preguntarte
nada.

## Carpetas

```
<proyecto>/
├── README.md            Inglés: qué es, fotos, cómo funciona, cómo fabricar y compilar
├── README.es.md         Lo mismo en español
├── LICENSE              MIT para el código (o CERN-OHL-P si el foco es el hardware)
├── .gitignore           Salidas de compilación y respaldos del CAD
├── firmware/            Proyecto del IDE tal cual (CubeIDE, ESP-IDF, PlatformIO...)
│   └── Makefile         Compilación por consola, sin el IDE (la usa el CI)
├── .github/workflows/   CI: compila en cada push y adjunta binarios y Gerber al release
├── hardware/
│   ├── <cad>/           Fuente del diseño: .f3z, .kicad_pro, .sch/.brd...
│   ├── gerbers/         Lo que se manda a fabricar, con nombres <proyecto>_vN.*
│   ├── bom/             bom.csv (Qty, Ref, Value, Part, Package, Description, MPN)
│   ├── libraries/       Símbolos y footprints propios
│   └── schematic.pdf    Esquemático exportado (se lee sin el CAD)
└── docs/
    ├── images/          Fotos de la placa armada, renders, capturas, GIFs
    └── ...              Notas de diseño, mediciones, hojas de datos propias
```

## Reglas

1. **Sin espacios ni tildes** en carpetas y archivos (`shieldtuner_v10.GTL`,
   no `Placa de circuito impreso v10.GTL`). Las rutas con espacios rompen
   scripts, CI y enlaces del README.
2. **La versión va en el nombre** de los archivos de fabricación (`_v10`) y
   coincide con la serigrafía de la placa. Cada placa que se manda a fabricar
   es un tag de git (`hw-v10`) con un release que adjunta el zip de Gerbers.
3. **Nada generado en git**: `Debug/`, `Release/`, `build/`, `.launch`,
   respaldos del CAD. Si se puede regenerar, va al `.gitignore`.
4. **Nada privado**: claves, rutas personales (`C:\Users\...`), IPs de la casa
   o código con licencia de terceros que no permita publicarlo.
5. **Exportar lo que se lee sin el programa**: esquemático en PDF, BOM en CSV,
   renders en PNG. Quien revisa el repo no tiene Fusion ni CubeIDE abierto.
6. **Todo lo que el build necesita va en el repo** (por ejemplo CMSIS-DSP en
   `firmware/Drivers/`), con rutas relativas: el proyecto compila en otra
   máquina y en el CI sin instalar nada aparte del toolchain.
7. **Commits con mensaje** en el estilo `tipo(alcance): qué cambia`
   (`feat(hw): agrega LED de estado`, `fix(fw): corrige escala de la FFT`).

## README: lo mínimo

- Una frase de qué es y **una imagen** arriba (foto o render).
- Cómo funciona: diagrama de bloques y los números que importan (frecuencias,
  resoluciones, consumos).
- Tabla de componentes clave y tabla de pines.
- Cómo compilar y grabar el firmware; cómo fabricar la placa.
- Tu rol si fue en equipo.
- Qué harías en la siguiente revisión: muestra criterio y honestidad técnica.

## Renders desde los Gerber

Sin abrir el CAD, con Python:

```bash
pip install gerbonara
python -c "from gerbonara import LayerStack; s=LayerStack.open('hardware/gerbers'); open('top.svg','w').write(str(s.to_pretty_svg(side='top')))"
```

El SVG se abre en el navegador; para PNG, una captura del navegador.
