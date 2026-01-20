### 📦 Gestión del Ambiente Virtual (Conda)

Para asegurar la reproducibilidad de los cálculos de grados de libertad, este proyecto utiliza un ambiente de Conda.

#### 1. Exportar el ambiente (Guardar)
Si has instalado nuevas librerías y deseas actualizar el archivo de configuración:

```bash
conda env export --no-builds > environment.yml
```

Para replicarlo en otra PC
```bash
conda env create -f environment.yml
```
