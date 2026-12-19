# Requisitos — 024 elasticity-2d

Status: aprovado · Data: 2026-12-18

## 1. Contexto e objetivo

A 021, a 022 e a 023 dão malhas de regiões com qualidade medida, mas a
análise (011) só conhece barras: as regiões ficam de fora ("regions are not
assigned yet"). Uma chapa, uma parede, uma seção de barragem ou uma peça
axissimétrica ainda não podem ser calculadas.

Esta feature dá a **elasticidade linear 2D**:
- os elementos `Tri3` (deformação constante) e `Quad4` (padrão ou com modos
  incompatíveis, à escolha por região);
- **estado plano de tensão**, **estado plano de deformação** e
  **axissimétrico**;
- a atribuição às regiões (material, espessura, estado, formulação);
- cargas de pressão e de tração nas bordas, forças em pontos, peso próprio,
  temperatura e deformação inicial;
- apoios e recalques em bordas e pontos, molas nos nós e molas distribuídas
  nas bordas;
- as tensões (componentes, principais, von Mises, Tresca), médias nos nós
  por região ou por elemento, à escolha;
- a ligação com barras no estado plano de tensão (um enrijecedor numa
  chapa).

Tudo é verificado contra soluções analíticas e benchmarks (REQ-G-16).

Elementos quadráticos (`Tri6`, `Quad8`) ficam para a 028; materiais não
isotrópicos e não lineares, para depois.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero atribuir material, espessura e estado
  plano a uma região malhada e calcular deslocamentos e tensões.
- **US-2** Como engenheiro, quero calcular peças de revolução (tubos,
  tanques, flanges) num corte axissimétrico.
- **US-3** Como engenheiro, quero carregar e apoiar as bordas e os pontos
  da região: pressão, tração, peso próprio, temperatura, apoios, recalques e
  molas (concentradas e distribuídas, como um solo elástico).
- **US-4** Como engenheiro, quero escolher a formulação do quadrilátero:
  a com modos incompatíveis (boa em flexão) ou a padrão.
- **US-5** Como engenheiro, quero ver as tensões, as principais e a de von
  Mises como mapa de cores, médias nos nós ou por elemento, e consultar o
  valor num ponto.
- **US-6** Como engenheiro, quero ligar vigas e treliças a uma chapa, num
  enrijecedor por exemplo.
- **US-7** Como engenheiro, quero confiar nos números: o programa reproduz
  soluções conhecidas.

## 3. Requisitos funcionais (EARS)

### Elementos e estados (`core`)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-024-01 | O `core` DEVE ter elementos de elasticidade linear isotrópica 2D sobre `Tri3` e `Quad4`, com dois GDL por nó (u, v), nos estados **plano de tensão** (com a espessura t), **plano de deformação** (por unidade de espessura) e **axissimétrico** (x = raio r ≥ 0, y = eixo; integrado sobre a volta inteira, 2π r). | US-1, US-2 |
| REQ-024-02 | O `Tri3` DEVE ser o triângulo de deformação constante. O `Quad4` DEVE ter duas formulações: **com modos incompatíveis** (Wilson–Taylor, condensados no elemento, com a correção que faz passar o patch test; padrão) e **padrão** (bilinear, integração 2×2). No axissimétrico, as duas também valem, com a deformação circunferencial u/r. | US-4 |
| REQ-024-03 | Os elementos DEVEM passar o patch test de deformação constante (os dois estados planos e o axissimétrico, as duas formulações do `Quad4`, em malhas distorcidas), dentro de 1e-10 relativo. | US-7 |
| REQ-024-04 | O sistema DEVE aceitar, por elemento, a variação de temperatura ΔT (ε₀ = α ΔT nas direções normais; no plano de deformação, a parte fora do plano incluída) e a deformação inicial (εx, εy, γxy; e εθ no axissimétrico), e as forças de corpo (o peso próprio da 010, ρ g). | US-3 |
| REQ-024-05 | O sistema DEVE dar, por elemento, as deformações e as tensões nos pontos de Gauss e nos nós do elemento (extrapoladas dos pontos de Gauss): σx, σy, τxy e σz (plano de deformação: ν(σx+σy) − E α ΔT; plano de tensão: 0); no axissimétrico, σr, σz, τrz e σθ. Delas, as principais no plano (σ1 ≥ σ2, e a terceira, σz ou σθ), a de von Mises e a de Tresca, com as três principais. | US-5 |

### Atribuição às regiões (`setup`)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-024-06 | O sistema DEVE permitir atribuir a regiões do desenho, a grupos de elementos 2D e a elementos escolhidos na malha (alvos da 010): o material, o estado (plano de tensão, plano de deformação, axissimétrico), a espessura (só no plano de tensão; padrão 1) e a formulação do `Quad4` (modos incompatíveis, o padrão, ou padrão). Cada mudança DEVE entrar no desfazer. | US-1, US-4 |
| REQ-024-07 | ENQUANTO uma região ou atribuição 2D estiver selecionada, O sistema DEVE mostrar e permitir editar no painel de propriedades e na árvore do modelo o material, o estado, a espessura e a formulação. | US-1 |
| REQ-024-08 | O modelo 2D DEVE estar no plano XY global. SE uma região atribuída não estiver nesse plano, OU, no axissimétrico, tiver um ponto com x < 0, ENTÃO a verificação da 011 DEVE recusar a análise, com a região. | US-1, US-2 |
| REQ-024-09 | Um modelo DEVE ter um só estado entre os elementos 2D. SE houver estados diferentes, ENTÃO a verificação DEVE recusar a análise, com as atribuições. | US-1 |

### Cargas, apoios e molas

| ID | Requisito | História |
|----|-----------|----------|
| REQ-024-10 | O sistema DEVE permitir escolher como alvo uma **borda de região** (um lado de um laço, pela região e pela posição dele, que segue a região nas edições que a mantêm) e as linhas, polilinhas e curvas do desenho que correm sobre bordas de regiões. Uma linha sobre uma borda sem atribuição de barra NÃO DEVE virar barra: só serve de alvo e não dá rigidez nem erro. A carga, o apoio ou a mola numa borda DEVE poder ser aplicada antes da malha e ficar guardada pela borda, não pela malha: a cada análise, ela DEVE ir aos elementos e nós da malha atual que estão sobre a borda, e assim continuar valendo depois de cada nova malha (outro tamanho, outro método, outro MESH). *(Esclarecido pelo mantenedor em 2026-12-18.)* | US-3 |
| REQ-024-11 | O sistema DEVE oferecer, num caso de carga, sobre bordas: **pressão** normal à borda (positiva empurrando para dentro da região) e **tração** (vetor global ou nas direções normal e tangente à borda), uniformes ou variando linearmente do início ao fim da borda; em força por área (plano de tensão: × t; plano de deformação: por unidade de espessura; axissimétrico: sobre a superfície de revolução). | US-3 |
| REQ-024-12 | O sistema DEVE aceitar nos pontos e nós da região as forças nodais da 010 (Fx, Fy; no axissimétrico, a força total da volta) e, nas regiões, o peso próprio, ΔT e a deformação inicial do REQ-024-04, por caso de carga. | US-3 |
| REQ-024-13 | O sistema DEVE permitir apoios (u, v; atalhos engaste e rolete em x ou em y) e recalques em bordas e em pontos/nós, como na 010. No axissimétrico, os nós sobre o eixo (x = 0) DEVEM ter u = 0 sozinhos, sem apoio do usuário. | US-3 |
| REQ-024-14 | O sistema DEVE permitir **molas nos nós** (rigidez kx, ky e, onde houver rotação de barra, kθ) em pontos e nós, e **molas distribuídas** nas bordas (rigidez por unidade de comprimento, global em x e y ou normal e tangente à borda, como um apoio elástico), integradas de forma consistente ao longo da borda. As forças nas molas DEVEM sair nos resultados. | US-3 |

### Barras junto com as regiões

| ID | Requisito | História |
|----|-----------|----------|
| REQ-024-15 | No plano de tensão, barras `Truss2D` e `Beam2D` DEVEM poder partilhar nós com os elementos 2D; a rotação só existe nos nós com viga. SE houver barras num modelo de plano de deformação ou axissimétrico, ENTÃO a verificação DEVE recusar a análise. | US-6 |

### Análise e resultados

| ID | Requisito | História |
|----|-----------|----------|
| REQ-024-16 | A análise estática linear da 011 (casos, combinações, progresso, cancelamento) DEVE resolver os modelos com elementos 2D e guardar nos resultados os deslocamentos, as reações, as forças nas molas e as tensões e deformações por elemento. A verificação DEVE recusar regiões sem material, sem E ou ν, com ν fora de (−1, 0,5) (no plano de deformação e no axissimétrico, ν < 0,5), espessura ≤ 0, e o modelo sem apoio suficiente (mecanismo), como na 011. | US-1 |
| REQ-024-17 | O sistema DEVE colorir os elementos 2D pela grandeza escolhida no dock Results: u, v, \|u\|; σx, σy, τxy, σz (ou σr, σz, τrz, σθ); σ1, σ2, σ3; von Mises; Tresca; εx, εy, γxy. Variando dentro do elemento pelos valores nos nós (interpolados). | US-5 |
| REQ-024-18 | O sistema DEVE oferecer, para as tensões e deformações, **média nos nós** (a média dos valores dos elementos que tocam o nó, só entre elementos com a mesma atribuição; sem misturar materiais, espessuras ou regiões de atribuições diferentes) e **por elemento** (os valores de cada elemento nos seus nós, sem média), trocando sem refazer a análise. | US-5 |
| REQ-024-19 | O clique num ponto de um elemento 2D com os resultados ligados DEVE mostrar o elemento, o nó mais próximo e os valores da grandeza (média e do elemento) e dos deslocamentos ali. As marcas do máximo e do mínimo da 012 DEVEM valer para os elementos 2D. | US-5 |
| REQ-024-20 | A deformada da 012 DEVE valer para os elementos 2D (os nós deslocados, as arestas acompanhando), com a escala automática, as reações nos apoios e as forças nas molas como na 012. | US-5 |
| REQ-024-21 | A exportação `.vtu` da 014 DEVE levar os elementos 2D com os deslocamentos e as tensões (média nos nós e por elemento). | US-5 |

### Projeto e textos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-024-22 | O arquivo de projeto DEVE ir à versão 8, com as atribuições 2D, as cargas e as molas de borda e de nó e os alvos por borda de região. Os projetos da versão 7 DEVEM abrir sem mudança. | US-1 |
| REQ-024-23 | Os textos novos (painéis, diálogos, menus, verificação, grandezas) DEVEM passar por `tr()` e ter a tradução pt_BR. As grandezas DEVEM ter as unidades do sistema do documento (010). | US-1 a US-7 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-024-01 | Uma chapa de 100 mil `Quad4` (~200 mil GDL), em plano de tensão, analisada (montagem, solução e tensões) em até 10 s em Release na máquina de referência; a troca entre média e por elemento em até 0,5 s. | Benchmark `bench_elasticity_2d` |
| NFR-024-02 | Benchmarks dentro das tolerâncias: patch test (1e-10); viga em balanço em flexão pura com `Quad4` de modos incompatíveis (exata, 1e-8) e padrão (registrada a rigidez a mais); membrana de Cook (E = 1, ν = 1/3, t = 1, plano de tensão, carga total 1: deslocamento do canto 25,1 com 32×32 de modos incompatíveis, dentro de 1%; o 23,96 citado na literatura não se reproduz com esses dados em três cálculos independentes, que convergem para ≈ 25,1); chapa com furo de Kirsch (concentração 3,0 dentro de 3% numa malha refinada); cilindro grosso de Lamé em plano de deformação e axissimétrico (σr, σθ dentro de 2%); NAFEMS LE1 (σyy = 92,7 MPa no ponto D dentro de 3%); barra impedida aquecida (σ = −E α ΔT, 1e-10). | Testes de verificação em `core` |
| NFR-024-03 | Montagem paralela dos elementos 2D, com resultado igual ao de uma thread (REQ-G-22). | Teste |
| NFR-024-04 | A cobertura de linhas de `core` continua ≥ 80% (constituição §6.5). | CI |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-024-01 a 05, NFR-024-02) Testes de `core`: patch tests,
  matrizes simétricas e positivas semidefinidas com os modos de corpo
  rígido certos (3 no plano, 1 no axissimétrico), os benchmarks do
  NFR-024-02, a temperatura e a deformação inicial, as tensões derivadas.
- [x] **AC-2** (REQ-024-06 a 09) Testes de `setup` e do `app`: a atribuição
  a uma região, a um grupo e a elementos; desfazer e refazer; o painel; a
  verificação (fora do plano, x < 0, estados misturados).
- [x] **AC-3** (REQ-024-10 a 14) Testes: a borda de região como alvo
  (segue a região num MOVE, fica inválida quando a região é recriada); a
  linha na borda sem virar barra; pressão, tração linear, forças, peso,
  ΔT; apoios e o eixo do axissimétrico; molas nos nós e nas bordas contra
  soluções à mão (uma faixa sobre apoio elástico).
- [x] **AC-4** (REQ-024-15) Teste: uma chapa com enrijecedor `Beam2D`
  contra uma referência; a recusa das barras em plano de deformação.
- [x] **AC-5** (REQ-024-16 a 20) Testes do `app`: a análise de uma chapa,
  as grandezas no dock, média e por elemento (sem média entre atribuições
  diferentes), a consulta, as marcas, a deformada, as reações e as forças
  nas molas.
- [x] **AC-6** (REQ-024-21, 22) Testes de `io`: o `.vtu` com os campos; ida
  e volta do projeto versão 8; um projeto versão 7 abre igual.
- [x] **AC-7** (REQ-024-23) Teste das traduções.
- [x] **AC-8** (NFR-024-01, 03) Benchmark dentro do limite, com o número
  em `tasks.md`; montagem com 1 e várias threads iguais.
- [ ] **AC-9** Roteiro manual: uma chapa com furo e um enrijecedor sob
  tração, com apoio elástico numa borda; um tubo axissimétrico sob
  pressão interna; as tensões médias e por elemento, a consulta e a
  deformada; os 30 FPS.

## 6. Fora de escopo

- Elementos quadráticos (`Tri6`, `Quad8`) e a elevação de ordem (028, 029).
- Materiais ortotrópicos, anisotrópicos, não lineares; contato.
- Placas e cascas (flexão fora do plano); elasticidade 3D (025).
- Estimativa de erro e refinamento adaptativo.
- Molas não lineares (só compressão, como o solo que descola).
- Cargas variando ao longo da borda além de linear (funções do usuário).
- Axissimétrico com cargas não axissimétricas (Fourier).
- Barras no plano de deformação e no axissimétrico (anéis e cascas de
  revolução).

## 7. Requisitos globais relacionados

REQ-G-12, REQ-G-13, REQ-G-14, REQ-G-15, REQ-G-16, REQ-G-17, REQ-G-18,
REQ-G-20, REQ-G-22, REQ-G-23, REQ-G-24.

## 8. Questões em aberto

Nenhuma. Decididas pelo mantenedor em 2026-12-18: as duas formulações do
`Quad4` à escolha do usuário (modos incompatíveis como padrão); cargas com
temperatura e deformação inicial, molas nos nós e molas distribuídas nas
bordas; tensões médias nos nós e por elemento, as duas na saída; barras
junto com as regiões no plano de tensão.
