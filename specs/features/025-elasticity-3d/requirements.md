# Requisitos — 025 elasticity-3d

Status: aprovado · Data: 2026-12-18

## 1. Contexto e objetivo

A 024 dá a elasticidade 2D. As malhas 3D já entram no programa pela
importação (Gmsh e os demais formatos da 004), com os grupos nomeados, e são
desenhadas, medidas (023) e salvas, mas a análise não as conhece: um bloco,
um suporte, uma peça maciça ainda não podem ser calculados.

Esta feature dá a **elasticidade linear 3D** sobre malhas importadas:
- os elementos `Tet4`, `Wedge6`, `Pyramid5` e `Hex8` (padrão ou com modos
  incompatíveis, à escolha por atribuição);
- a atribuição de material e formulação aos grupos de volume;
- cargas de pressão e de tração em faces, forças em nós, peso próprio,
  temperatura e deformação inicial; apoios e recalques em faces e nós;
  molas nos nós e molas distribuídas nas faces;
- as faces escolhidas pelos grupos de superfície da malha importada ou
  clicadas no viewport;
- um **solver iterativo** (gradientes conjugados pré-condicionados), escolhido
  sozinho para os modelos 3D grandes, com a escolha manual nas
  configurações da análise;
- as tensões 3D: mapa de cores na superfície externa, **plano de corte**
  móvel com as tensões no interior, consulta por elemento e tabelas.

Tudo é verificado contra soluções analíticas e benchmarks (REQ-G-16).

A geração de malha 3D a partir dos sólidos desenhados fica para a 026
(varredura) e a 037 (Delaunay 3D); os elementos quadráticos, para a 028; a
ligação de vigas e cascas a sólidos, para a 036.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero importar a malha 3D de uma peça, atribuir
  o material aos seus volumes e calcular deslocamentos e tensões.
- **US-2** Como engenheiro, quero carregar e apoiar as faces da peça
  (pressão, tração, apoios, recalques, molas de base) pelos grupos que vieram
  com a malha ou clicando nas faces.
- **US-3** Como engenheiro, quero escolher a formulação do hexaedro: a com
  modos incompatíveis (boa em flexão) ou a padrão.
- **US-4** Como engenheiro, quero resolver modelos grandes (centenas de
  milhares a um milhão de GDL) num desktop, vendo o progresso e podendo
  cancelar.
- **US-5** Como engenheiro, quero ver as tensões na superfície e dentro da
  peça, num plano de corte que eu movo, e consultar o valor num elemento.
- **US-6** Como engenheiro, quero confiar nos números: o programa reproduz
  soluções conhecidas.

## 3. Requisitos funcionais (EARS)

### Elementos (`core`)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-025-01 | O `core` DEVE ter elementos de elasticidade linear isotrópica 3D sobre `Tet4`, `Wedge6`, `Pyramid5` e `Hex8`, com três GDL por nó (u, v, w). | US-1 |
| REQ-025-02 | O `Tet4` DEVE ser o tetraedro de deformação constante; o `Wedge6`, o prisma linear; o `Pyramid5`, a pirâmide linear (funções racionais, para ligar hexaedros a tetraedros). O `Hex8` DEVE ter duas formulações: **com modos incompatíveis** (Wilson–Taylor 3D, condensados no elemento, com a correção que faz passar o patch test; padrão) e **padrão** (trilinear, integração 2×2×2). | US-3 |
| REQ-025-03 | Os elementos DEVEM passar o patch test de deformação constante (as quatro formas e as duas formulações do `Hex8`, em malhas distorcidas e misturadas), dentro de 1e-10 relativo. | US-6 |
| REQ-025-04 | O sistema DEVE aceitar, por elemento, a variação de temperatura ΔT (ε₀ = α ΔT nas três direções normais), a deformação inicial (as seis componentes) e as forças de corpo (o peso próprio da 010, ρ g). | US-2 |
| REQ-025-05 | QUANDO um elemento tiver jacobiano não positivo num ponto de integração, a verificação DEVE recusar a análise nomeando o elemento (a 023 já o marca como invertido). | US-1 |

### Atribuição (`setup`)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-025-06 | O usuário DEVE poder atribuir a grupos de volume da malha importada (ou a elementos 3D selecionados) um material e, para o `Hex8`, a formulação. A mesma atribuição vale para todas as formas de elemento do alvo. | US-1, US-3 |
| REQ-025-07 | Os elementos 2D de uma malha 3D importada (as faces dos grupos de superfície) NÃO DEVEM ser analisados como chapas: servem só de alvo das faces. SE o usuário atribuir uma chapa (024) a eles, a verificação DEVE recusar nomeando o grupo. | US-2 |
| REQ-025-08 | QUANDO um elemento 3D ficar sem atribuição e a análise for pedida, a verificação DEVE avisar, com a contagem e um grupo de exemplo, e o elemento fica fora da análise (como na 024). | US-1 |

### Faces, cargas, apoios e molas

| ID | Requisito | História |
|----|-----------|----------|
| REQ-025-09 | Uma face de elemento 3D DEVE poder ser alvo por: (a) um **grupo de superfície** da malha importada, cujas faces são casadas às faces dos elementos 3D pelos nós; (b) **faces clicadas** no viewport (Shift ou Ctrl acrescenta), com a opção de estender a escolha às faces vizinhas da superfície externa até um ângulo limite entre as normais (padrão 30°). | US-2 |
| REQ-025-10 | QUANDO uma face de um grupo de superfície não casar com a face de nenhum elemento 3D, a verificação DEVE avisar com a contagem e o grupo. | US-2 |
| REQ-025-11 | As faces DEVEM receber **pressão** (normal, positiva para dentro) e **tração** (vetor nos eixos globais), uniformes, em força por área, com a resultante igual à integral exata na face. | US-2 |
| REQ-025-12 | Faces e nós DEVEM receber **apoios e recalques** em u, v, w (os da 010), e os nós, **forças** concentradas. | US-2 |
| REQ-025-13 | Faces DEVEM receber **molas distribuídas** (rigidez por área nas três direções globais, ou normal e tangencial, como uma base elástica), integradas na face; nós DEVEM receber **molas** concentradas (as da 024). As forças nas molas saem nos resultados. | US-2 |
| REQ-025-14 | As cargas, os apoios e as molas de face DEVEM ficar presos ao alvo (o grupo ou as faces escolhidas). QUANDO a malha for reimportada, os alvos por grupo DEVEM ser refeitos pelo nome; os por face clicada DEVEM ficar marcados como desatualizados até serem escolhidos de novo (o mesmo tratamento dos alvos por elemento hoje). | US-2 |
| REQ-025-15 | Treliças (`Truss3D`) PODEM partilhar nós com os elementos 3D (só translações). SE uma viga ou casca partilhar nó com um elemento 3D, a verificação DEVE recusar nomeando o nó (a ligação de rotações fica para a 036). | US-1 |

### Solver

| ID | Requisito | História |
|----|-----------|----------|
| REQ-025-16 | O sistema DEVE ter um solver iterativo de **gradientes conjugados pré-condicionado** para K simétrica positiva definida, paralelo (REQ-G-22), com tolerância relativa do resíduo configurável (padrão 1e-8) e um limite de iterações. | US-4 |
| REQ-025-17 | A escolha DEVE ser **automática por padrão**: o iterativo para modelos com elementos 3D acima de um limite de GDL (definido no design pela medição), o direto nos demais. O usuário DEVE poder forçar o direto ou o iterativo nas configurações da análise; a escolha é salva no projeto. | US-4 |
| REQ-025-18 | Durante a solução iterativa, a barra de status DEVE mostrar a etapa, a iteração e o resíduo, e o Cancel DEVE interromper em até 1 s. | US-4 |
| REQ-025-19 | SE o iterativo não convergir no limite de iterações, ENTÃO a análise DEVE falhar com o resíduo alcançado e a sugestão (malha, apoios que deixem um mecanismo, ou o solver direto); SE K não for positiva definida (um mecanismo), a mensagem DEVE ser a mesma do direto, com o nó e a direção quando o direto os acharia. | US-4 |
| REQ-025-20 | O relatório da análise DEVE trazer o solver usado, as iterações, o resíduo final, os GDL e o tempo de cada etapa. | US-4 |

### Resultados

| ID | Requisito | História |
|----|-----------|----------|
| REQ-025-21 | O resultado DEVE trazer, por elemento 3D, as seis tensões e as seis deformações nos cantos (extrapoladas dos pontos de integração) e no centroide; e as grandezas σxx, σyy, σzz, τxy, τyz, τzx, as principais σ1 ≥ σ2 ≥ σ3, von Mises, Tresca e as deformações, médias nos nós (sem misturar atribuições) ou por elemento, como na 024. | US-5 |
| REQ-025-22 | O viewport DEVE pintar a superfície externa da malha 3D pela grandeza escolhida, com a deformada e a legenda da 024. | US-5 |
| REQ-025-23 | O usuário DEVE poder ligar um **plano de corte** normal a X, Y ou Z (ou a um eixo do UCS corrente), movê-lo por arraste ou por valor, e ver o lado de cá removido e a seção pintada pela grandeza, interpolada dentro dos elementos cortados. O corte DEVE acompanhar a deformada e a troca de grandeza sem recalcular a análise, a ≥ 30 FPS na malha de 1 milhão de elementos (REQ-G-20). | US-5 |
| REQ-025-24 | Um clique num elemento DEVE mostrar suas tensões (centroide e cantos) no painel de propriedades; o painel de resultados DEVE ter a tabela de tensões dos elementos 3D e a de forças nas molas. | US-5 |
| REQ-025-25 | A exportação `.vtu` DEVE levar as tensões 3D por célula e a média nos nós. | US-5 |

### Projeto e textos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-025-26 | O projeto DEVE salvar as atribuições 3D, os alvos de face, as cargas e molas de face, a escolha do solver e os resultados 3D (nova versão do formato, com migração da anterior). | US-1 |
| REQ-025-27 | Os textos novos DEVEM estar em inglês no código e traduzidos para pt_BR. | — |

## 4. Requisitos não funcionais

| ID | Requisito | Verificação |
|----|-----------|-------------|
| NFR-025-01 | Um modelo de **1 milhão de GDL** em `Hex8` (≈ 330 mil elementos) DEVE ser resolvido pelo iterativo em Release nesta máquina com memória de pico < 8 GB; o tempo de cada etapa é medido e registrado. A meta de 60 s do REQ-G-21 fica registrada e é cobrada na 038. | `bench_elasticity_3d` |
| NFR-025-02 | Benchmarks dentro das tolerâncias: patch test (1e-10); viga em balanço em flexão pura com `Hex8` de modos incompatíveis (exata em malha retangular, 1e-8) e padrão (registrada a rigidez a mais); cilindro grosso de Lamé em 3D (σr, σθ dentro de 2%); esfera oca sob pressão interna (dentro de 2%); NAFEMS LE10 (placa grossa, σyy no ponto D = −5,38 MPa dentro de 3%); bloco impedido aquecido (σ = −E α ΔT / (1 − 2ν), 1e-10); o iterativo e o direto dando os mesmos deslocamentos dentro de 1e-6 relativo. | Testes de verificação em `core` |
| NFR-025-03 | Montagem e solução paralelas, com resultado igual (montagem) ou dentro da tolerância (iterativo) ao de uma thread (REQ-G-22). | Teste |
| NFR-025-04 | A cobertura de linhas de `core` continua ≥ 80% (constituição §6.5). | CI |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-025-01 a 05, NFR-025-02) Testes de `core`: patch tests,
  benchmarks, temperatura, deformação inicial, peso, jacobiano negativo.
- [ ] **AC-2** (REQ-025-06 a 08, 15) Testes de `setup`: atribuição por
  grupo de volume e por elemento; as faces 2D de uma malha 3D fora da
  análise; a mensagem dos elementos sem atribuição; treliça ligada e viga
  recusada.
- [ ] **AC-3** (REQ-025-09 a 14) Testes: grupo de superfície casado às faces
  (e o aviso das que não casam); faces clicadas com a extensão por ângulo;
  pressão e tração com a resultante exata; molas de face e de nó; os alvos
  depois de reimportar a malha.
- [ ] **AC-4** (REQ-025-16 a 20, NFR-025-03) Testes do solver: o iterativo
  igual ao direto; a escolha automática e a forçada; o cancelamento; a falta
  de convergência e o mecanismo com a mensagem; o relatório.
- [ ] **AC-5** (REQ-025-21 a 24) Testes do `app` e do `render`: as grandezas
  3D, médias e por elemento; a superfície pintada; o plano de corte (a
  seção certa num cubo conhecido, o arraste, a troca de grandeza); a
  consulta e as tabelas.
- [ ] **AC-6** (REQ-025-25, 26) Testes de `io`: o `.vtu`; ida e volta do
  projeto; um projeto da versão anterior abre.
- [ ] **AC-7** (REQ-025-27) Teste das traduções.
- [ ] **AC-8** (NFR-025-01) Benchmark com o número registrado em `tasks.md`.
- [ ] **AC-9** Roteiro manual: uma peça importada do Gmsh com grupos, com
  pressão numa face, apoio em outra, faces clicadas e uma base elástica; o
  iterativo com o progresso e o Cancel; a superfície e o plano de corte
  pintados, a deformada, a consulta; os 30 FPS.

## 6. Fora de escopo

- Geração de malha 3D dos sólidos desenhados (026, 037) e a ligação das
  faces de um sólido desenhado aos alvos (com os geradores).
- Elementos quadráticos (`Tet10`, `Hex20`) e a elevação de ordem (028, 029).
- Ligação de vigas e cascas a sólidos (036).
- Materiais ortotrópicos, anisotrópicos, não lineares; contato.
- Cargas variando na face (hidrostática, funções do usuário) e pressão
  seguidora.
- Solvers externos (PARDISO, MUMPS) e GPU; a meta de 60 s do REQ-G-21 (038).
- Isosuperfícies, vários planos de corte ao mesmo tempo, cortes por
  superfícies curvas.
- Estimativa de erro e refinamento adaptativo.

## 7. Requisitos globais relacionados

REQ-G-12, REQ-G-13, REQ-G-14, REQ-G-15, REQ-G-16, REQ-G-17, REQ-G-18,
REQ-G-20, REQ-G-21, REQ-G-22, REQ-G-23, REQ-G-24.

## 8. Questões em aberto

Nenhuma. Decididas pelo mantenedor em 2026-12-18: modelos 3D vindos das
malhas importadas, com alvos pelos grupos e por faces clicadas; `Tet4`,
`Wedge6`, `Pyramid5` e `Hex8` nas duas formulações (modos incompatíveis
como padrão); solver escolhido sozinho, com a escolha manual, e a medição
de 1 milhão de GDL; resultados na superfície, no plano de corte, na
consulta e nas tabelas. Decididos pelo agente e aprovados: cargas de
face uniformes; treliças ligadas aos sólidos e vigas recusadas (036).
