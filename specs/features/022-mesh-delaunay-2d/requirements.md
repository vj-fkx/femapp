# Requisitos — 022 mesh-delaunay-2d

Status: aprovado · Data: 2026-12-18

## 1. Contexto e objetivo

A 021 malha as regiões de três ou quatro cantos sem furos com a
interpolação transfinita e deixa de fora as outras (furos, cantos demais
ou de menos, elementos invertidos). Uma chapa com furos, um disco ou um
contorno irregular ainda não têm malha.

Esta feature dá o gerador **não estruturado** do `mesher`: a
**triangulação de Delaunay restrita com refinamento de qualidade**
(Ruppert/Chew, com predicados exatos), com controle de tamanho global, por
região e graduado perto de detalhes pequenos. Com o elemento `Quad`, os
triângulos são **recombinados e divididos** para dar uma malha toda de
`Quad4`. A malha livre passa a ser o **padrão de toda região**; a
estruturada da 021 vira uma escolha por região. Tudo continua ligado às
barras e às regiões vizinhas numa malha conforme só.

As métricas de qualidade e o destaque de elementos ruins são da 023; a
elasticidade 2D e as atribuições às regiões, da 024.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero malhar qualquer região, com furos e
  bordas curvas, digitando MESH, sem ter de escolher cantos.
- **US-2** Como engenheiro, quero escolher entre triângulos e uma malha
  toda de quadriláteros.
- **US-3** Como engenheiro, quero controlar a densidade: o tamanho do MESH
  para tudo, um tamanho por região, e a malha mais fina sozinha perto de
  furos pequenos, lados curtos e partes estreitas, sem saltos bruscos de
  tamanho.
- **US-4** Como engenheiro, quero escolher a malha estruturada da 021 numa
  região quando ela servir melhor, e misturar regiões livres e
  estruturadas, ligadas nos mesmos nós.
- **US-5** Como engenheiro, quero que vigas e pontos desenhados dentro de
  uma chapa ou na sua borda fiquem ligados a ela, num enrijecedor por
  exemplo.
- **US-6** Como engenheiro, quero salvar e reabrir o projeto com o método e
  o tamanho de cada região.

## 3. Requisitos funcionais (EARS)

### Método e tamanho por região

| ID | Requisito | História |
|----|-----------|----------|
| REQ-022-01 | Cada região DEVE ter um método de malha, **Livre** (padrão) ou **Estruturado**, guardado junto das opções da 021 (ADR 0020). | US-1, US-4 |
| REQ-022-02 | Cada região DEVE ter um tamanho de elemento opcional; sem ele vale o tamanho do MESH. Com o MESH sem tamanho, o tamanho padrão de uma região livre DEVE ser 1/20 da diagonal da caixa dela. | US-3 |
| REQ-022-03 | QUANDO uma região for Estruturada, O sistema DEVE malhá-la como na 021 (cantos, divisões, `Quad4`/`Tri3`); SE ela não puder ser estruturada (furos, cantos, inversão), ENTÃO O sistema DEVE malhá-la como Livre e dizer o motivo no relatório. | US-4 |

### A malha livre

| ID | Requisito | História |
|----|-----------|----------|
| REQ-022-04 | O sistema DEVE malhar uma região Livre, com qualquer número de furos e lados retos ou curvos, por uma triangulação de Delaunay restrita ao contorno, com os predicados `orient2d` e `incircle` exatos. | US-1 |
| REQ-022-05 | O sistema DEVE dividir as bordas pelo tamanho local, com os nós sobre a curva, e refinar a triangulação (inserção de circuncentros e divisão de segmentos invadidos) até todo triângulo ter ângulo mínimo de pelo menos 20°, exceto os que tocam um canto do contorno de ângulo menor que 60° e os que tocam um trecho de borda partilhado com outra região ou com uma barra (emenda aprovada com o design, ADR 0021). | US-1 |
| REQ-022-06 | O sistema DEVE fazer a malha mais fina perto de lados curtos, de furos pequenos e de partes estreitas (o tamanho local não passa da metade da distância entre bordas que não se tocam), e limitar o crescimento do tamanho entre elementos vizinhos a uma razão de 1,3. | US-3 |
| REQ-022-07 | Os elementos de uma região Livre de elemento `Tri` DEVEM ser `Tri3`. | US-2 |
| REQ-022-08 | Com o elemento `Quad`, O sistema DEVE juntar os triângulos em pares (`Quad4`) pela qualidade do quadrilátero, e dividir depois todo elemento em quadriláteros (um `Quad4` em quatro, um `Tri3` em três), para que a região fique toda de `Quad4`; a triangulação de partida usa o dobro do tamanho, para o resultado ficar perto do tamanho pedido. Os nós novos das bordas DEVEM ficar sobre a curva. | US-2 |
| REQ-022-09 | O sistema DEVE suavizar os nós internos da malha livre (Laplace com a restrição de não piorar nenhum elemento), sem mover os nós das bordas. | US-1, US-2 |
| REQ-022-10 | SE um elemento ficar invertido ou degenerado, ENTÃO O sistema DEVE deixar a região de fora e dizer qual no relatório (REQ-G-10). | US-1 |

### Conformidade com as barras e as regiões vizinhas

| ID | Requisito | História |
|----|-----------|----------|
| REQ-022-11 | Num lado comum entre uma região Livre e uma Estruturada, a Livre DEVE usar os nós do lado da Estruturada; entre duas Livres, o lado comum DEVE ser dividido uma vez e usado pelas duas. | US-4 |
| REQ-022-12 | As barras e os pontos sobre a borda de uma região Livre DEVEM partilhar os nós dela: as pontas, os vértices e os cruzamentos viram nós da borda, e os trechos da barra sobre a borda são as arestas da malha. | US-5 |
| REQ-022-13 | As barras e os pontos dentro de uma região Livre DEVEM entrar como restrições da triangulação: cada barra vira uma sequência de arestas da malha, com os seus elementos `Line2` (ou `Line3`) nos mesmos nós; cada ponto, um nó da malha. (Na 021, numa região Estruturada, continuam avisados como soltos.) | US-5 |
| REQ-022-14 | SE duas regiões se sobrepuserem, ENTÃO O sistema DEVE recusar a malha e dizer quais e onde. | US-4 |

### Comando, painel, relatório

| ID | Requisito | História |
|----|-----------|----------|
| REQ-022-15 | O MESHREGION DEVE ganhar as opções Método (Livre/Estruturado) e Tamanho (um número > 0, ou Auto), cada uma um passo de desfazer, como as da 021. | US-3, US-4 |
| REQ-022-16 | O painel de propriedades de uma região DEVE mostrar e editar o método e o tamanho; os campos da malha estruturada (cantos, divisões) ficam só para leitura numa região Livre. | US-3, US-4 |
| REQ-022-17 | O relatório do MESH DEVE dizer, por região, o método usado, o número de elementos e o menor ângulo; as regiões Estruturadas que caíram para Livre e por quê; as regiões deixadas de fora. | US-1 |
| REQ-022-18 | A geração DEVE mostrar progresso e aceitar o cancelamento pelo Esc, como na 021 (REQ-G-05); o resultado DEVE ser o mesmo com qualquer número de threads. | US-1 |
| REQ-022-19 | O mapa da malha DEVE dar, como na 021, a região de cada elemento e as bordas (região e lado ou laço) de cada nó, e a barra de cada elemento de barra. | US-5 |
| REQ-022-20 | Os textos novos DEVEM estar em `tr()` com a tradução pt_BR. | — |

### Projeto

| ID | Requisito | História |
|----|-----------|----------|
| REQ-022-21 | O projeto DEVE passar à versão 7, com o método e o tamanho das regiões, escritos só quando fora do padrão. Os projetos das versões 5 e anteriores DEVEM abrir com as regiões Livres; os da versão 6 (021), com as regiões Estruturadas, para que a malha deles não mude. | US-6 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-022-01 | Uma região de 1 milhão de `Tri3` DEVE ser malhada em até 5 s, e a mesma toda de `Quad4` (cerca de 1 milhão) em até 6 s; 1000 regiões livres somando 1 milhão de `Tri3` em até 4 s (Release, 8 núcleos ou mais, o melhor de três). | `bench_delaunay` |
| NFR-022-02 | A triangulação antes do refinamento DEVE ser de Delaunay restrita (nenhum nó dentro do círculo circunscrito de um triângulo e visível dele), e todo triângulo refinado DEVE cumprir o REQ-022-05. | Testes de `mesher` com polígonos aleatórios |
| NFR-022-03 | A cobertura de linhas de `mesher` DEVE seguir em pelo menos 80%. | Job de cobertura no CI |
| NFR-022-04 | Testes de conformidade (toda aresta interna em exatamente dois elementos, a borda igual à divisão do contorno, nenhum nó solto), de qualidade (nenhum invertido; `Quad4` com ângulos entre 10° e 170°) e de casos degenerados (pontos colineares e cocirculares, lados quase nulos, furo tocando a borda, cantos de 1°), em milhares de polígonos aleatórios com semente fixa. | Testes de `mesher` |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-022-04, 05, 07, NFR-022-02, 04) Testes: um quadrado, uma
  chapa com três furos, um disco, uma peça com spline e um contorno com
  canto de 10°, em `Tri3`, com a conformidade, a propriedade de Delaunay
  restrita e o ângulo mínimo; os polígonos aleatórios.
- [x] **AC-2** (REQ-022-06) Testes: o tamanho perto de um furo pequeno e de
  uma parte estreita, e a razão entre vizinhos ≤ 1,3.
- [x] **AC-3** (REQ-022-08, 09, 10) Testes: as mesmas regiões todas de
  `Quad4`, com os ângulos no limite e os nós das bordas sobre as curvas.
- [x] **AC-4** (REQ-022-01, 02, 03, 11, 12, 13, 14) Testes: regiões Livres e
  Estruturadas lado a lado com os nós comuns; uma Estruturada que cai para
  Livre; uma viga na borda e um enrijecedor dentro de uma chapa; um ponto
  dentro; a sobreposição recusada.
- [x] **AC-5** (REQ-022-17, 18, 19) Testes: o relatório, o mapa, 1 e várias
  threads iguais, o cancelamento.
- [x] **AC-6** (REQ-022-15, 16, 20) Testes do `app`: o MESHREGION com o
  método e o tamanho, desfazer e refazer; o painel; os textos traduzidos.
- [x] **AC-7** (REQ-022-21) Testes de `io`: ida e volta; uma região da
  versão 6 abre Estruturada, uma da versão 5 abre Livre.
- [x] **AC-8** (NFR-022-01) Benchmark dentro do limite, com o número em
  `tasks.md`.
- [ ] **AC-9** (REQ-022-01 a 17) Roteiro manual: uma chapa com furos e um
  enrijecedor, em triângulos e em quadriláteros; uma região estruturada
  vizinha; o tamanho numa região; os 30 FPS com 1 milhão de elementos.

## 6. Fora de escopo

- Métricas de qualidade na tela, destaque de elementos ruins e suavização
  por otimização (Winslow, ângulo) (023).
- Elementos quadráticos (`Tri6`, `Quad8`) (v0.6).
- Malha de faces de sólidos e de superfícies curvas (027) e 3D (v0.5).
- Tamanho em pontos escolhidos ou ao longo de barras (campo de tamanho
  livre); camadas de contorno (boundary layers); malha anisotrópica.
- Atribuições às regiões e a análise 2D (024).

## 7. Requisitos globais relacionados

REQ-G-05, REQ-G-06, REQ-G-08, REQ-G-10, REQ-G-20, REQ-G-23.

## 8. Questões em aberto

Nenhuma. Decididas pelo mantenedor em 2026-12-18: a malha livre como
padrão de toda região, a estruturada como escolha; toda de `Quad4` pela
recombinação seguida da divisão; tamanho global, por região e graduado.
