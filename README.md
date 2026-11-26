# 3D_KF_Based_AUV

## Introdução

**Autor**: Juan Ramón Belchior de França Silva

**Orientador**: Prof. Dr. Cairo Lúcio Nascimento Júnior

**Título**: Reconstrução 3D de Ambientes Submersos Usando Veículo Subaquático e Fusão Sensorial (Dissertação de Mestrado, ITA, 2024)

Este software está disponível em:
> **GitHub**: https://github.com/Intelligent-Machines-Lab/3D_KF_Based_AUV

A dissertação e a apresentação da defesa estão neste repositório:
> **Dissertação**: [Dissertation_JUAN_R_B_F_SILVA.pdf](Dissertation_JUAN_R_B_F_SILVA.pdf)  
> **Apresentação**: [Presentation_JUAN_R_B_F_SILVA.pdf](Presentation_JUAN_R_B_F_SILVA.pdf)

Artigo relacionado:
> FRANÇA SILVA, J. R. B. de; ARAÚJO FILHO, L. E. S.; NASCIMENTO JR., C. L.; ADABO, G. J. **AUV Kalman filter-based trajectory estimation using a combination of acoustic and inertial sensors**. IEEE International Systems Conference (SysCon), 2024. https://doi.org/10.1109/SysCon61195.2024.10553602

## Resumo

Este trabalho estima a trajetória e a orientação de um veículo subaquático e, a partir delas, reconstrói em 3D o ambiente inspecionado. Os dados vêm do projeto de P&D *Sistema Autônomo para Inspeção de Túneis de Adução* (ITA), que construiu os veículos VITA-1 e VITA-2.

<p align="center">
  <img src="docs/images/vita_prototipos.jpg" width="70%"><br>
  <em>Protótipos VITA-1 (esquerda) e VITA-2 (direita).</em>
</p>

Um **Filtro de Kalman Estendido (EKF)** funde as medidas de IMU, DVL, magnetômetro, sensor de pressão e GPS-RTK (quando disponível). O filtro estima o erro de 15 estados: velocidade, posição, ângulos de Euler e os *biases* do acelerômetro e do girômetro. A formulação é uma versão 3D da implementação 2D de Santos (ITA, 2011). A trajetória estimada é combinada com as leituras do sonar de perfilamento (Imagenex 881L) para gerar a nuvem de pontos do ambiente. No CloudCompare, a nuvem é convertida em malha 3D pelo método de Poisson, e o ICP alinha as nuvens de ida e de volta de um mesmo experimento.

<p align="center">
  <img src="docs/images/arquitetura.png" width="85%"><br>
  <em>Arquitetura proposta (processamento offline).</em>
</p>

<p align="center">
  <img src="docs/images/ekf.png" width="70%"><br>
  <em>Etapas do EKF: inicialização, propagação com a IMU e atualização com DVL, GPS, pressão e ângulos.</em>
</p>

A solução foi validada com dados simulados e reais em três cenários e comparada com o *Dead Reckoning* (DVL + filtro complementar). O EKF teve erro menor que o Dead Reckoning em todos os casos, principalmente em operações longas, porque estima e compensa o *bias* da IMU.

| Cenário | Dimensões | Trajeto |
|---|---|---|
| Barragem de Capão Preto | ≈150 m de extensão, ≈3 m de profundidade | ida e volta, na superfície |
| Túnel de Jaguari | ≈200 m de extensão, ≈4 m de diâmetro | ida e volta |
| Túnel de Monte Claro | ≈1200 m de extensão, ≈10 m de diâmetro | apenas ida |

<p align="center">
  <img src="docs/images/rms_ekf_vs_dr.png" width="55%"><br>
  <em>Erro RMS de posição por trechos de 10 s no túnel de Monte Claro (simulação): EKF (vermelho) e Dead Reckoning (azul).</em>
</p>

<p align="center">
  <img src="docs/images/capao_preto_icp.png" width="70%"><br>
  <em>Barragem de Capão Preto (dados reais): (a) nuvens de ida e volta; (b) registro; (c) nuvens alinhadas pelo ICP; (d) malha 3D obtida pelo método de Poisson.</em>
</p>

<p align="center">
  <img src="docs/images/jaguari_icp.png" width="60%"><br>
  <em>Túnel de Jaguari (dados reais): mesmo procedimento; em (d), vista interna do túnel reconstruído.</em>
</p>

<p align="center">
  <img src="docs/images/monte_claro_real_malha.jpg" width="70%"><br>
  <em>Túnel de Monte Claro (dados reais): malha 3D obtida pelo método de Poisson (resolução 1). As cores seguem a coordenada Z e mostram a queda do túnel ao longo do trajeto.</em>
</p>

<p align="center">
  <img src="docs/images/monte_claro_sim_vista_interna.jpg" width="49%">
  <img src="docs/images/monte_claro_real_vista_interna.png" width="49%"><br>
  <em>Túnel de Monte Claro, vista interna da reconstrução 3D: simulação (esquerda) e dados reais (direita), com resolução de Poisson de (a) 0,5, (b) 1, (c) 2,5 e (d) 5.</em>
</p>

## Pré-requisitos

Software utilizado neste trabalho:
- **MATLAB R2024b** com os toolboxes:
  - Navigation Toolbox (ou Sensor Fusion and Tracking Toolbox): `quaternion`, `quat2eul`, `waypointTrajectory`, `magcal`
  - Computer Vision Toolbox: `pointCloud`, `pcshow`, `pcviewer`
  - Aerospace Toolbox: `quatrotate` (usado apenas por `simTrajectory.m`)
- **CloudCompare**, com o plugin *Poisson Surface Reconstruction*, para gerar a malha 3D e aplicar o ICP
- **ROS Noetic**, usado apenas para converter os arquivos `.bag` em `.mat`. Não é necessário para reproduzir os resultados, pois os `.mat` já estão em `DATA/`.

O computador utilizado foi um **Acer Predator Helios 300** com as seguintes especificações:
- **PROCESSADOR**: Intel Core i7-12700H
- **PLACA DE VÍDEO**: NVIDIA GeForce RTX 3060
- **MEMÓRIA RAM**: 16 GB
- **ARMAZENAMENTO**: 1 TB

> **Atenção:** o código foi desenvolvido no Windows e os caminhos usam `\` (por exemplo, `".\DATA\REAL_CAPAO_PRETO\"` em `main.m`). No Linux ou no macOS, troque `\` por `/` nos caminhos de `main.m`, `simTrajectory.m`, `patchPointCloud.m` e das funções `plot*.m` que salvam figuras.

## Estrutura

```
3D_KF_Based_AUV/
├── main.m                 # script principal: escolhe o conjunto de dados e o que executar
├── simTrajectory.m        # gera os dados sintéticos dos sensores (cenários SIM_*)
├── functions/
│   ├── KF_BASED.m         # Filtro de Kalman Estendido
│   ├── DeadReackoning.m   # Dead Reckoning, usado na comparação
│   ├── plotData.m         # gera os gráficos e as nuvens de pontos
│   ├── patchPointCloud.m  # exporta a nuvem de pontos (.csv) para o CloudCompare
│   ├── capaoPreto.m, jaguari.m, monteClaro.m   # trajetórias simuladas (waypoints)
│   ├── MAG_CAL.m          # calibração do magnetômetro
│   └── ...                # funções auxiliares (rotação, erros, gráficos)
├── DATA/                  # dados de cada experimento (.mat)
└── docs/images/           # figuras deste README
```

### **DATA**

Cada pasta contém os dados de um experimento:

| Pasta | Cenário | Tipo | GPS-RTK |
|---|---|---|---|
| `SIM_CAPAO_PRETO` | Barragem de Capão Preto | simulado | sim |
| `REAL_CAPAO_PRETO` | Barragem de Capão Preto (VITA-1, 11/11/2021) | real | sim |
| `SIM_JAGUARI` | Túnel de Jaguari | simulado | não |
| `REAL_JAGUARI_1` | Túnel de Jaguari (19/08/2021) | real | não |
| `REAL_JAGUARI_J2_IDA`, `REAL_JAGUARI_J2_VOLTA` | Túnel de Jaguari, trechos de ida e volta de um segundo ensaio | real | não |
| `SIM_MONTE_CLARO` | Túnel de Monte Claro | simulado | não |
| `REAL_MONTE_CLARO` | Túnel de Monte Claro (VITA-2, 10/01/2022) | real | não |

Conteúdo de cada pasta:
- **Dados dos sensores**: `imu_data`, `dvl_data`, `mag_data`, `depth_data`, `gps_data`, `rpy_data` e `p881L_data` (sonar)
- **Calibração e parâmetros**: `mag_cal` (calibração do magnetômetro) e `PARAMS` (matrizes `Q`, `R`, `P` e `betta` do EKF, já ajustadas para o experimento)
- **Verdade de referência** (somente nas pastas `SIM_*`): `gt_pos`, `gt_vel`, `gt_eul`, `gt_bias_accel` e `gt_bias_gyro`
- **Resultados já calculados**: `KFCSV*`, `DRCSV` e `mat_*`
- **`READ-ME.md`**: local, arquivo `.bag` de origem e declinação magnética

Os conjuntos `REAL_JAGUARI_2` e `REAL_FOZ_CHAPECO`, que aparecem em `main.m`, não estão incluídos no repositório.

## Reprodução dos experimentos

Todos os passos são executados no MATLAB, com a **raiz do repositório como pasta atual**.

### 1. Estimar a trajetória (EKF e Dead Reckoning)

Em `main.m`, escolha o conjunto de dados e a ação:

```matlab
dataset = DATASET.REAL_CAPAO_PRETO;   % qualquer pasta da tabela acima
run     = RUN.KF_DR;
```

| `run` | O que faz |
|---|---|
| `RUN.PLOT` | Apenas plota os resultados já salvos na pasta. É a forma mais rápida de ver as figuras da dissertação. |
| `RUN.KF_DR` | Executa o EKF e o Dead Reckoning e plota a comparação |
| `RUN.KF` / `RUN.DR` | Executa apenas o EKF ou apenas o Dead Reckoning |
| `RUN.PLOT_RAW` | Plota os dados brutos dos sensores |
| `RUN.FOLDER` | Apenas registra o conjunto escolhido em `MAIN.mat` |

Execute `main.m`. Serão exibidos os gráficos de posição, velocidade, ângulos de Euler, *biases* e inovações do EKF, a comparação EKF × Dead Reckoning e as nuvens de pontos geradas com cada trajetória. Nos cenários simulados, também aparece o erro RMS em relação à verdade de referência.

Observações:
- `RUN.KF`, `RUN.DR` e `RUN.KF_DR` **sobrescrevem** os resultados salvos na pasta do conjunto.
- A pasta `REAL_MONTE_CLARO` não contém `mat_Pk.mat` nem `mat_Pk_1.mat`. Para esse conjunto, execute `RUN.KF_DR` antes de usar `RUN.PLOT`.
- O EKF usa o `PARAMS.mat` de cada pasta. Os valores de `PARAMS` em `main.m` só substituem esse arquivo se `UPDATA_KF_PARAMS = true`.
- Com `SAVE_PLOTS = 1`, as figuras são salvas em `<pasta>/figs/` e `<pasta>/figs/matlab/`. Crie essas subpastas antes de executar.

### 2. Gerar a nuvem de pontos

Depois de executar o EKF, crie a subpasta `ptClouds` dentro da pasta do conjunto e chame, na janela de comandos:

```matlab
patchPointCloud()
```

A função modela o feixe do sonar e gera, em `<pasta>/ptClouds/`, arquivos `.csv` com as colunas `x y z nx ny nz`:
- `KF_points_patch_volta.csv`: nuvem densa, gerada com a trajetória do EKF
- `KF_points_volta.csv`: nuvem gerada com a trajetória do EKF
- `DR_points_volta.csv`: nuvem gerada com a trajetória do Dead Reckoning

Apesar do sufixo `_volta`, por padrão os arquivos contêm a trajetória completa. Para separar a ida e a volta (necessário para o ICP), descomente as linhas correspondentes no final de `patchPointCloud.m`.

### 3. Reconstrução 3D no CloudCompare

1. Abra o `.csv` (*File > Open*), associando as três últimas colunas às normais (`Nx`, `Ny`, `Nz`).
2. **ICP (opcional)**: com as nuvens de ida e de volta abertas, use *Tools > Registration > Fine registration (ICP)* e depois una as duas (*Edit > Merge*).
3. **Malha 3D**: use *Plugins > Poisson Surface Reconstruction* com os parâmetros da dissertação:
   - interpolação linear
   - condição de contorno de Neumann
   - 1,5 amostras por nó
   - peso por ponto igual a 2
   - resolução de 0,1 a 0,4 (Capão Preto), 0,5 a 1 (Jaguari) ou 0,5 a 5 (Monte Claro)

### 4. (Opcional) Regerar os dados simulados

1. Em `main.m`, escolha um conjunto `SIM_*` e `run = RUN.FOLDER`. Execute.
2. Crie a subpasta `figs` dentro da pasta do conjunto.
3. Execute `simTrajectory.m`. Os dados dos sensores e a verdade de referência da pasta são sobrescritos. Os ruídos e *biases* simulados estão definidos no início do script.
4. Volte a `main.m` e execute com `run = RUN.KF_DR`.

Como o ruído é aleatório (`rng("shuffle")`), os resultados variam um pouco em relação aos da dissertação.

## Como citar

```bibtex
@mastersthesis{francasilva2024,
  author = {França Silva, Juan Ramón Belchior de},
  title  = {Reconstrução 3D de Ambientes Submersos Usando Veículo Subaquático e Fusão Sensorial},
  school = {Instituto Tecnológico de Aeronáutica},
  address = {São José dos Campos, SP},
  year   = {2024}
}
```
