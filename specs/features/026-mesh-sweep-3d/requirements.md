# Requisitos — 026 mesh-sweep-3d

Status: aprovado · Data: 2026-12-21

## 1. Contexto e objetivo

A 025 calcula sólidos elásticos, mas só sobre malhas importadas: os sólidos
desenhados (019b) ou lidos de um STEP (020) ficam fora do MESH. Quem desenha
uma peça no femapp ainda precisa de outro programa para malhá-la.

Esta feature dá a **malha por varredura**: a malha 2D de uma face (021, 022)
é levada em camadas por uma extrusão ou por uma revolução e vira `Hex8` e
`Wedge6`. Ela vale para:
- os **sólidos** cuja forma é uma extrusão reta ou uma revolução, seja qual
  for a origem deles (EXTRUDE, REVOLVE, primitivas, SLICE, booleanas, STEP):
  o MESH reconhece a forma sozinho;
- as **regiões** com uma varredura própria, sem desenhar o sólido.

Os sólidos que se tocam partilham os nós da face comum, de modo que uma peça
complexa pode ser cortada com o SLICE em partes que se varrem e calculada
inteira. Materiais, cargas, apoios e molas passam a ser atribuídos ao sólido
e às **faces** dele, e continuam valendo depois de um novo MESH.

A malha de sólidos quaisquer, por tetraedros, é da 037; a de superfícies
curvas soltas, da 027.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero digitar MESH e ter os sólidos que desenhei
  ou importei em hexaedros, sem dizer como cada um foi feito.
- **US-2** Como engenheiro, quero cortar uma peça complexa em partes simples
  e ter uma malha só, ligada entre as partes.
- **US-3** Como engenheiro, quero controlar o tamanho, o número de camadas, a
  direção da varredura e o tipo de elemento de cada sólido.
- **US-4** Como engenheiro, quero varrer uma região por uma altura ou por um
  ângulo sem desenhar o sólido.
- **US-5** Como engenheiro, quero dar o material a um sólido e clicar nas
  faces dele para pôr cargas, apoios e molas, sem refazer nada quando mudo o
  tamanho da malha.
- **US-6** Como engenheiro, quero saber quais sólidos ficaram sem malha e por
  quê.
- **US-7** Como engenheiro, quero salvar e reabrir o projeto com tudo isso.

## 3. Requisitos funcionais (EARS)

### O que se varre

| ID | Requisito | História |
|----|-----------|----------|
| REQ-026-01 | QUANDO o usuário der MESH, O sistema DEVE reconhecer, pela geometria das faces, os sólidos que são uma **extrusão reta** (duas faces planas, iguais e paralelas, ligadas por paredes ao longo de uma só direção, que pode ser oblíqua) ou uma **revolução** (um perfil plano girado em torno de um eixo, em volta parcial ou completa), com ou sem furos passantes, qualquer que seja a origem do sólido. | US-1 |
| REQ-026-02 | O sistema SÓ DEVE aceitar a forma reconhecida SE a varredura dela reproduzir o volume e a caixa do sólido dentro de 1e-6 relativo; senão o sólido conta como não varrível. Onde a caixa do OpenCASCADE é maior que o sólido (uma zona de esfera), o lado de dentro da caixa é conferido pelos triângulos do sólido, a 1e-2 da diagonal (aprovado em 2026-12-21). | US-1 |
| REQ-026-03 | QUANDO um sólido puder ser varrido de mais de um modo (um bloco tem três direções; um cilindro, extrusão ou revolução), O sistema DEVE escolher um modo que ligue o sólido aos vizinhos (REQ-026-14) e, entre os que ligam, a extrusão antes da revolução e a menor altura; o usuário PODE fixar o modo e a direção (REQ-026-17). | US-1, US-3 |
| REQ-026-04 | SE um sólido não puder ser varrido, ENTÃO O sistema DEVE deixá-lo de fora, malhar os demais e dizer no relatório qual e por quê (REQ-G-10), com a sugestão de cortá-lo com o SLICE. | US-6 |
| REQ-026-05 | Uma região DEVE poder ter uma **varredura**: por um vetor (altura na normal ou uma direção) ou por um eixo do plano dela e um ângulo (até 360°). QUANDO ela tiver uma, o MESH DEVE dar os elementos 3D da varredura no lugar dos 2D. Valem as recusas do EXTRUDE e do REVOLVE (direção no plano, eixo fora do plano, eixo que cruza o perfil). | US-4 |

### A malha

| ID | Requisito | História |
|----|-----------|----------|
| REQ-026-06 | O sistema DEVE malhar a face de partida com os geradores 2D (livre da 022 ou estruturado da 021) e levá-la em camadas: cada `Quad4` vira `Hex8`, e cada `Tri3`, `Wedge6`. | US-1, US-3 |
| REQ-026-07 | Os nós das paredes, das bordas e dos cantos DEVEM ficar sobre a geometria do sólido, dentro da tolerância do desenho. | US-1 |
| REQ-026-08 | O número de camadas DEVE vir do tamanho do elemento (na revolução, medido no maior raio, com no máximo 30° por camada), ou de um número dado pelo usuário, com camadas iguais ou graduadas para uma ponta ou para as duas. | US-3 |
| REQ-026-09 | Numa revolução completa, a última camada DEVE se ligar à primeira nos mesmos nós. | US-1 |
| REQ-026-10 | QUANDO o perfil de uma revolução tocar o eixo, O sistema DEVE usar ali `Wedge6`, `Pyramid5` e `Tet4`, com os nós do eixo únicos, sem nenhum elemento de aresta nula. | US-1 |
| REQ-026-11 | Todo elemento DEVE ter jacobiano positivo (a medida da 023); SE algum não tiver, ENTÃO O sistema DEVE deixar o sólido de fora e dizer o motivo. | US-1, US-6 |
| REQ-026-12 | A geração DEVE mostrar o progresso e aceitar o cancelamento pelo Esc, mantendo a malha anterior (REQ-G-05, REQ-G-10); o resultado DEVE ser o mesmo com qualquer número de threads. | US-1 |

### Sólidos que se tocam

| ID | Requisito | História |
|----|-----------|----------|
| REQ-026-13 | QUANDO dois sólidos (ou regiões varridas) tiverem uma face comum inteira, com o mesmo contorno, a malha DEVE ser conforme nela: os mesmos nós e as mesmas faces de elemento dos dois lados. | US-2 |
| REQ-026-14 | Para isso, O sistema DEVE propagar o número de divisões e a malha das faces comuns entre os sólidos ligados, e malhar como estruturada a face de partida que encosta na parede de um vizinho. Um número de divisões dado pelo usuário vence o tamanho; dois números diferentes na mesma aresta são um conflito. | US-2, US-3 |
| REQ-026-15 | SE dois sólidos se tocarem só em parte de uma face, se atravessarem, tiverem divisões em conflito ou não houver modos de varredura que os liguem, ENTÃO O sistema DEVE recusar a malha, manter a anterior e dizer quais sólidos, onde e o que fazer (cortar com o SLICE, unir com o UNION, mudar as divisões). | US-2, US-6 |
| REQ-026-16 | O sistema DEVE malhar no mesmo MESH os sólidos, as regiões e as barras do desenho. As barras e as regiões 2D NÃO se ligam aos sólidos nesta feature; QUANDO tocarem um, O sistema DEVE avisar que ficaram soltas dele. | US-1 |

### Opções, comandos e painel

| ID | Requisito | História |
|----|-----------|----------|
| REQ-026-17 | Cada sólido e cada região varrida DEVE ter as suas opções de malha: tamanho (ou o do MESH; sem nenhum, 1/20 da diagonal da caixa), elemento (**hexaedros**, o padrão, ou prismas), malha da face de partida (livre ou estruturada), número de camadas e graduação e, no sólido, o modo e a direção da varredura (ou automáticos). Elas DEVEM acompanhar o sólido nas cópias e nas transformações. | US-3 |
| REQ-026-18 | O comando **MESHSOLID** DEVE editar as opções dos sólidos escolhidos, e o **MESHSWEEP**, pôr, mudar e tirar a varredura das regiões escolhidas; os dois também no menu e no painel de propriedades, cada mudança um passo de desfazer (REQ-G-06). | US-3, US-4 |
| REQ-026-19 | O relatório do MESH DEVE dizer, por sólido e região varrida, o modo usado, as camadas, os elementos por tipo e a pior qualidade; e os deixados de fora, com o motivo. | US-6 |

### Atribuições

| ID | Requisito | História |
|----|-----------|----------|
| REQ-026-20 | O usuário DEVE poder atribuir material e formulação (025), deformação inicial, temperatura e peso próprio a um **sólido** ou a uma região varrida; a atribuição vale para os elementos 3D deles em qualquer malha. | US-5 |
| REQ-026-21 | O usuário DEVE poder escolher as **faces** de um sólido ou de uma região varrida clicando nelas no viewport (Shift ou Ctrl acrescenta; Enter confirma; Esc cancela) e pôr nelas pressão, tração, molas de face, apoios, recalques e forças nos nós (025). | US-5 |
| REQ-026-22 | A atribuição a uma face DEVE ser guardada pelo sólido e pela face, nunca pela malha, e resolvida na malha de cada análise. | US-5 |
| REQ-026-23 | QUANDO o sólido for movido, girado, espelhado, escalado ou copiado, as atribuições DEVEM seguir as faces dele. QUANDO for editado (booleana, SLICE, concordância, chanfro), O sistema DEVE manter as atribuições nas faces que continuam sobre a mesma superfície e avisar das que se perderam; SE um alvo não existir mais, ENTÃO a verificação DEVE recusar a análise nomeando o item (REQ-G-14). | US-5 |
| REQ-026-24 | QUANDO uma análise tiver uma atribuição num sólido sem malha, a verificação DEVE dizer qual sólido e por que ele não foi malhado. | US-5, US-6 |
| REQ-026-25 | As atribuições 2D (regiões planas e bordas, 024) de uma região que ganhou uma varredura DEVEM ficar guardadas sem efeito, com um aviso, e voltar a valer sem a varredura. | US-4, US-5 |

### Projeto, exportação e textos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-026-26 | O projeto DEVE passar à versão 10, com as opções de malha dos sólidos, a varredura das regiões e os alvos por face; os projetos anteriores DEVEM abrir sem mudança. | US-7 |
| REQ-026-27 | A malha DEVE ter um grupo de volume por sólido e um grupo de superfície por face com atribuição, também no `.vtu`. | US-7 |
| REQ-026-28 | Os textos novos DEVEM estar em `tr()` com a tradução pt_BR. | — |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-026-01 | Um sólido de 1 milhão de `Hex8` DEVE ser malhado em até 10 s, e 1000 blocos ligados somando 1 milhão, em até 15 s (Release, na máquina de referência, o melhor de três). | `bench_sweep` |
| NFR-026-02 | O volume da malha DEVE ser igual ao do sólido dentro de 1e-10 relativo nos sólidos de faces planas, e tender a ele com o quadrado do tamanho nos de faces curvas. | Testes de `mesher` |
| NFR-026-03 | Testes de conformidade (toda face interna em exatamente dois elementos, nenhum nó solto nem repetido), de qualidade (nenhum invertido) e de casos degenerados, em sólidos variados com semente fixa. | Testes de `mesher` |
| NFR-026-04 | O caminho inteiro DEVE reproduzir a solução conhecida: o cilindro grosso de Lamé e uma viga em balanço, desenhados, malhados, atribuídos pelas faces e calculados, dentro de 2%. | Teste de integração |
| NFR-026-05 | O viewport DEVE manter ≥ 30 FPS com a malha de 1 milhão de `Hex8` (REQ-G-20). | Roteiro manual |
| NFR-026-06 | A cobertura de linhas de `mesher` DEVE seguir em pelo menos 80%. | CI |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-026-01 a 04) Testes do reconhecimento: bloco, cilindro,
  tubo, extrusão oblíqua, perfil com furos, revolução parcial e completa,
  esfera, cone e toro; uma peça vinda de um STEP; e um bloco com aresta
  concordada na direção errada e uma peça em degraus, recusados com o motivo.
- [x] **AC-2** (REQ-026-05 a 12, NFR-026-02, 03) Testes da malha: elementos
  por tipo, nós sobre a geometria, camadas e graduação, volta fechada, eixo,
  jacobiano, cancelamento, 1 e várias threads iguais.
- [x] **AC-3** (REQ-026-13 a 16) Testes: dois blocos lado a lado e um sobre
  o outro; um cilindro cortado em quatro; uma peça em L cortada com o SLICE;
  o contato parcial, a interseção e o conflito recusados com o lugar.
- [x] **AC-4** (REQ-026-17 a 19) Testes do `geom` e do `app`: os comandos, o
  painel, desfazer e refazer, o relatório.
- [x] **AC-5** (REQ-026-20 a 25) Testes do `setup` e do `app`: atribuições
  ao sólido e às faces que valem depois de um MESH com outro tamanho, de um
  MOVE, de uma cópia e de um SLICE; a face perdida e o sólido sem malha.
- [x] **AC-6** (REQ-026-26, 27) Testes de `io`: ida e volta; um projeto da
  versão 9 abre; os grupos no `.vtu`.
- [x] **AC-7** (REQ-026-28) Teste das traduções.
- [x] **AC-8** (NFR-026-01, 04) O benchmark com o número em `tasks.md` e o
  teste de integração.
- [ ] **AC-9** (NFR-026-05) Roteiro manual: desenhar um suporte, cortá-lo com
  o SLICE, malhar, pôr material, apoio e pressão pelas faces, calcular, mudar
  o tamanho e calcular de novo; uma peça de um STEP; uma região varrida; os
  30 FPS.

## 6. Fora de escopo

- Tetraedros em sólidos quaisquer (037) e hexaedros não estruturados.
- Varredura ao longo de uma curva, com torção ou com a seção mudando de
  tamanho, e entre faces diferentes; o corte automático de um sólido em
  partes.
- Ligar sólidos que se tocam só em parte de uma face (malha não conforme,
  contato, restrições multiponto).
- Ligar barras e regiões 2D aos sólidos (036); malha de superfícies curvas
  soltas (027).
- Atribuições a arestas e vértices de sólidos; cargas que variam na face.
- Elementos quadráticos (028, 029).

## 7. Requisitos globais relacionados

REQ-G-05, REQ-G-06, REQ-G-08, REQ-G-10, REQ-G-12, REQ-G-14, REQ-G-20,
REQ-G-23, REQ-G-24.

## 8. Questões em aberto

Nenhuma. Decididas pelo mantenedor em 2026-12-21: varrer os sólidos
reconhecidos e também as regiões; malha conforme entre sólidos que se tocam;
atribuições aos sólidos e às faces deles.
