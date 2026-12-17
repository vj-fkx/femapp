# Requisitos — 019b solids-modeling

Status: aprovado · Data: 2026-12-13

## 1. Contexto e objetivo

A 019 deu os planos de trabalho (UCS) e as regiões, mas o desenho ainda não
tem volumes. Para modelar uma peça maciça, um bloco de fundação, uma ligação
ou uma chapa grossa, o engenheiro precisa de **sólidos**. E as features que
vêm depois precisam deles como dado: a importação e a exportação STEP e IGES
(020), a malha das faces curvas (027) e a de tetraedros (037). Esta feature
dá:

- os **sólidos** como entidade do desenho, com camada e cor;
- a criação por **extrusão** e **revolução** de regiões e de curvas
  fechadas, e as **primitivas** BOX, CYLINDER, SPHERE, CONE, WEDGE e TORUS,
  todas no plano de trabalho (019);
- as **booleanas de sólidos** (os UNION, SUBTRACT e INTERSECT da 019,
  estendidos), o **SLICE** por um plano e a **concordância** e o
  **chanfro** de arestas (FILLETEDGE, CHAMFEREDGE);
- o **MASSPROP** de sólidos (volume, centroide, momentos de inércia);
- os sólidos na tela (faces sombreadas e arestas), na seleção, nos snaps,
  nas transformações e no painel de propriedades;
- o projeto na versão 5 do formato, com os sólidos, abrindo os da versão 4.

Decisões do mantenedor em 2026-12-11 (na divisão da 019): as primitivas
BOX, CYLINDER, SPHERE, CONE, WEDGE e TORUS; a edição com SLICE e
concordância e chanfro de arestas; o EXTRUDE e o REVOLVE apagam os perfis
por padrão, com a mesma opção de mantê-los do REGION (REQ-019-15).

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero criar blocos, cilindros, esferas, cones,
  cunhas e toros com medidas exatas no plano de trabalho, para montar
  peças maciças rapidamente.
- **US-2** Como engenheiro, quero extrudar e revolucionar regiões e
  contornos fechados, para fazer sólidos com a forma de uma seção ou de uma
  peça de revolução.
- **US-3** Como engenheiro, quero unir, subtrair, intersectar e cortar
  sólidos, e arredondar ou chanfrar as arestas deles, para chegar à forma
  final da peça.
- **US-4** Como engenheiro, quero o volume, o centroide e os momentos de
  inércia de um sólido, para conferir a geometria e as propriedades de
  massa.
- **US-5** Como engenheiro, quero ver, escolher, mover, girar, copiar e
  salvar sólidos como as outras entidades, e usar os vértices e as arestas
  deles nos snaps.

## 3. Requisitos funcionais (EARS)

### A entidade sólido

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019b-01 | O desenho DEVE ter a entidade sólido: um volume fechado e válido (uma ou mais cascas fechadas, sem autointerseção), com as faces planas, cilíndricas, cônicas, esféricas, toroidais e de forma livre e as arestas exatas, com camada e cor como as outras entidades (016). | US-1, US-2 |
| REQ-019b-02 | Toda operação que cria ou muda sólidos DEVE dar sólidos válidos; SE o resultado de uma operação não for um sólido válido (ou a operação falhar no núcleo geométrico), ENTÃO O sistema DEVE recusá-la com uma mensagem que diga o motivo, sem mudar o desenho. | US-1, US-2, US-3 |

### Primitivas

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019b-03 | O sistema DEVE oferecer BOX: um canto, o canto oposto da base (ou as opções Cube e Length) e a altura; a opção Center começa pelo centro. A base fica no plano de trabalho, com as arestas nos eixos X e Y dele. | US-1 |
| REQ-019b-04 | O sistema DEVE oferecer CYLINDER (CYL): o centro da base, o raio (ou Diameter) e a altura (ou Axis endpoint, a outra ponta do eixo); e CONE: o centro da base, o raio da base (ou Diameter), a altura (ou Axis endpoint) e a opção Top radius, que faz o tronco de cone. A base fica no plano de trabalho, a menos do Axis endpoint. | US-1 |
| REQ-019b-05 | O sistema DEVE oferecer SPHERE: o centro e o raio (ou Diameter); WEDGE (WE): como o BOX, com a face inclinada descendo do lado do primeiro canto ao longo do X; e TORUS (TOR): o centro, o raio do toro (ou Diameter) e o raio do tubo (ou Diameter), com o eixo no Z do plano de trabalho. | US-1 |
| REQ-019b-06 | As medidas das primitivas DEVEM aceitar pontos (com os snaps e o rastreamento polar), distâncias digitadas e a entrada dinâmica (016); a altura e o Axis endpoint aceitam valores negativos (para o lado −Z). SE uma medida for zero, ou o raio do tubo do TORUS não for menor que o raio do toro, ENTÃO O sistema DEVE recusar o valor e repetir o pedido. | US-1 |

### Extrusão e revolução

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019b-07 | QUANDO o usuário der EXTRUDE (EXT) e escolher perfis, O sistema DEVE criar um sólido por perfil, empurrando-o na normal do plano dele pela altura dada (por número ou por ponto, negativa para o outro lado), ou pela opção Direction (dois pontos, que dão o sentido e o comprimento). | US-2 |
| REQ-019b-08 | QUANDO o usuário der REVOLVE (REV) e escolher perfis, O sistema DEVE criar um sólido por perfil, girando-o em torno de um eixo dado por dois pontos ou pelas opções Object (uma linha ou um trecho reto de polilinha), X, Y e Z (os eixos do UCS atual pela origem dele), pelo ângulo dado em graus (padrão 360, o sinal pela regra da mão direita no eixo). | US-2 |
| REQ-019b-09 | Os perfis do EXTRUDE e do REVOLVE DEVEM ser regiões (019), que dão os furos ao sólido, e as entidades planas fechadas (círculo, elipse, polilinha fechada, spline fechada), cada uma como uma região sem furos. SE uma entidade escolhida for aberta, não plana ou cruzar a si mesma, ou a direção da extrusão ficar no plano do perfil, ou o eixo da revolução não estiver no plano do perfil ou o cruzar, ENTÃO O sistema DEVE deixá-la de fora e informar quantos sólidos foram criados e quantas entidades ignoradas, por motivo. | US-2 |
| REQ-019b-10 | O EXTRUDE e o REVOLVE DEVEM apagar os perfis usados, no mesmo passo do desfazer, a menos que a configuração de manter as origens (REQ-019-15) esteja ligada; SE um perfil tiver uma atribuição do modelo (010), ENTÃO O sistema DEVE mantê-lo e avisar. | US-2 |

### Booleanas, corte e arestas

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019b-11 | O UNION, o SUBTRACT e o INTERSECT (REQ-019-16) DEVEM aceitar sólidos, com as mesmas regras de escolha: o resultado DEVE ser um ou mais sólidos (um por parte conexa), no lugar dos de entrada, num só passo do desfazer, com a camada e a cor do primeiro escolhido. SE o resultado for vazio, ENTÃO O sistema DEVE apagar os sólidos de entrada e avisar, como nas regiões. | US-3 |
| REQ-019b-12 | SE uma booleana misturar regiões e sólidos, ENTÃO O sistema DEVE recusá-la com uma mensagem, sem mudar o desenho. | US-3 |
| REQ-019b-13 | O sistema DEVE oferecer SLICE (SL): escolher sólidos, dar o plano de corte (por três pontos, ou pelas opções XY, YZ e ZX do UCS atual por um ponto, ou Object, o plano de uma entidade plana) e depois um ponto do lado a manter ou a opção Both. Cada sólido cortado DEVE dar um ou mais sólidos por lado mantido, com a camada e a cor dele, num passo do desfazer; os sólidos que o plano não corta ficam como estão. | US-3 |
| REQ-019b-14 | O sistema DEVE oferecer FILLETEDGE: escolher arestas de sólidos (o clique escolhe a aresta mais próxima do sólido sob o cursor, e a opção Chain junta as arestas tangentes a ela) e o raio (opção Radius, que fica guardado no desenho), e arredondar as arestas escolhidas, num passo do desfazer por sólido. | US-3 |
| REQ-019b-15 | O sistema DEVE oferecer CHAMFEREDGE: escolher arestas de sólidos como no FILLETEDGE, com as distâncias nas duas faces (opção Distance, guardadas no desenho, iguais por padrão), e chanfrar as arestas escolhidas, num passo do desfazer por sólido. | US-3 |
| REQ-019b-16 | SE o raio ou as distâncias não couberem nas faces vizinhas das arestas (ou o núcleo geométrico não conseguir arredondar ou chanfrar), ENTÃO O sistema DEVE recusar a operação com uma mensagem, sem mudar o sólido. | US-3 |

### Medição

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019b-17 | O MASSPROP (REQ-019-20) DEVE aceitar sólidos: o volume (e a massa, com densidade 1, como o AutoCAD), a área da superfície, a caixa envolvente, o centroide, os momentos e produtos de inércia, os raios de giração e os momentos e direções principais em torno do centroide, nos eixos do UCS atual, mostrados na linha de comando. Com mais de um sólido, os valores DEVEM ser os do conjunto. SE a escolha misturar regiões e sólidos, ENTÃO O sistema DEVE recusar com uma mensagem. | US-4 |

### Os sólidos no desenho

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019b-18 | O viewport DEVE desenhar os sólidos com as faces sombreadas na cor deles, escondendo o que fica atrás, e as arestas como linhas, sem esconder as linhas e as arestas que estão sobre as faces. O sistema DEVE oferecer os estilos Wireframe (só as arestas) e Shaded with Edges (padrão), por View ▸ Visual Style, guardados no projeto. | US-5 |
| REQ-019b-30 | Nos dois estilos visuais, O sistema DEVE desenhar em cada face curva de um sólido as isolinhas: N linhas de parâmetro constante em cada uma das duas direções da face, recortadas pelo contorno dela, com N (de 0 a 2047, padrão 4) dado pelo comando ISOLINES (na linha de comando e em View ▸ Visual Style ▸ Isolines...) e guardado no projeto; 0 não desenha isolinhas. SE o valor dado não for um inteiro de 0 a 2047, ENTÃO O sistema DEVE repetir o pedido com uma mensagem. As isolinhas DEVEM ser escolhidas pelo clique, pela janela e pelo cruzamento como as arestas, e não têm snaps. | US-5 |
| REQ-019b-19 | Os sólidos DEVEM ser escolhidos pelo clique nas arestas ou nas faces (a face mais próxima sob o cursor), pela janela (inteiros dentro) e pelo cruzamento (qualquer aresta ou parte de face dentro), e realçados como as outras entidades. | US-5 |
| REQ-019b-20 | Os snaps de extremidade (os vértices), meio, centro, interseção, perpendicular, tangente e mais próximo (005, 016) DEVEM valer nas arestas dos sólidos, como nas curvas. | US-5 |
| REQ-019b-21 | MOVE, COPY, ROTATE, MIRROR, SCALE, ARRAY e ERASE DEVEM aceitar sólidos; os sólidos DEVEM ter um grip no centroide, que só move. As cotas feitas por snap em arestas de sólidos ficam sem associação. | US-5 |
| REQ-019b-22 | OFFSET, TRIM, EXTEND, FILLET, CHAMFER, JOIN, BREAK e EXPLODE DEVEM deixar os sólidos de fora, com a mensagem de entidades ignoradas, como fazem com as cotas (018). | US-5 |
| REQ-019b-23 | O painel de propriedades DEVE mostrar, para um sólido, a camada, a cor, o volume, a área da superfície, o número de faces e o centroide, só para leitura, menos a camada e a cor. | US-4 |
| REQ-019b-24 | Os sólidos NÃO DEVEM receber atribuições do modelo nem entrar no MESH nesta feature (ficam para a 025, 027 e 037); uma atribuição ou um MESH com sólidos escolhidos DEVE ignorá-los com um aviso. Criar, mudar ou apagar um sólido DEVE deixar a malha desatualizada (009), por ser geometria. | US-5 |

### Projeto, módulos e interface

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019b-25 | O projeto (014) DEVE passar à versão 5 do formato, nos dois formatos (binário e texto), com os sólidos (a topologia e a geometria exata das faces e das arestas, a camada e a cor), o estilo visual, o número de isolinhas e as medidas guardadas do FILLETEDGE e do CHAMFEREDGE. A descrição dos sólidos NÃO DEVE depender do formato de arquivo de uma versão do núcleo geométrico. Salvar, abrir e salvar de novo DEVE dar o mesmo arquivo. | US-5 |
| REQ-019b-26 | QUANDO o usuário abrir um projeto da versão 4, O sistema DEVE convertê-lo em memória para a versão 5, sem sólidos e com o estilo padrão. SE o arquivo for de uma versão mais nova, ENTÃO O sistema DEVE recusá-lo como hoje (014). | US-5 |
| REQ-019b-27 | Os sólidos, os comandos e as propriedades de massa DEVEM ficar no módulo `geom`, sem Qt nem GPU, com testes automáticos; o OpenCASCADE só dentro de `geom` e fora dos headers públicos (ADR 0001). O desenho dos sólidos fica no `render`, e os menus e os painéis no `app`. | US-1 a US-5 |
| REQ-019b-28 | Os comandos novos DEVEM estar nos menus (Draw ▸ Solids com Box, Cylinder, Cone, Sphere, Wedge, Torus, Extrude e Revolve; Modify ▸ Solid Editing com Slice, Fillet Edges e Chamfer Edges; o Modify ▸ Region Booleans da 019 passa a Modify ▸ Booleans, com Union, Subtract e Intersect para regiões e sólidos; View ▸ Visual Style, com Isolines... para o ISOLINES) e na linha de comando, com os textos por `tr()`. Os nomes e atalhos dos comandos ficam em inglês; a tradução pt_BR vai para a passada de traduções. | US-1 a US-3 |
| REQ-019b-29 | A criação, as booleanas, o SLICE, o FILLETEDGE, o CHAMFEREDGE e as transformações dos sólidos DEVEM ser passos do desfazer; a troca do estilo visual e do número de isolinhas não. | US-3, US-5 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-019b-01 | O volume, a área da superfície, o centroide e os momentos de inércia DEVEM bater com as fórmulas fechadas a 1e-9 relativo nos sólidos de faces planas (blocos, cunhas, prismas extrudados de polígonos com furos) e a 1e-6 relativo nos de faces curvas (cilindros, cones, troncos, esferas, toros, revoluções de retângulos, concordâncias de bloco), também longe da origem (1e6) e num UCS girado. | Testes de `geom` |
| NFR-019b-02 | As booleanas de sólidos conhecidos (dois blocos, bloco menos cilindro, esfera e bloco) DEVEM dar os volumes exatos com as tolerâncias do NFR-019b-01, e os sólidos de saída DEVEM passar na verificação de validade do núcleo geométrico. | Testes de `geom` |
| NFR-019b-03 | Um SUBTRACT de 100 cilindros de um bloco DEVE levar no máximo 2 s; um FILLETEDGE nas 12 arestas de um bloco, no máximo 0,5 s; abrir um projeto com 1 mil sólidos (cilindros com furo), no máximo 2 s. | Benchmark em Release |
| NFR-019b-04 | Com 1 mil sólidos (cilindros com furo) na tela, o viewport DEVE manter ≥ 30 FPS na órbita (NFR-005-02), e montar a geometria de tela deles DEVE levar no máximo 1 s quando já montada uma vez, e 1,1 s na primeira vez (com as malhas a fazer), na máquina de referência (6 núcleos, 12 threads). Revisto em 2026-12-16 (T38): a primeira vez media 1,02 s, e o mantenedor preferiu manter o ângulo de 0,2 rad da malha a engrossá-la. | Benchmark em Release; roteiro manual |
| NFR-019b-05 | A cobertura de linhas de `geom` DEVE seguir em pelo menos 80%. | Job de cobertura no CI |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-019b-01 a 06, NFR-019b-01) Testes de `geom`: cada
  primitiva pela sessão, com cada opção, num UCS girado e longe da origem,
  contra as fórmulas fechadas; as recusas das medidas.
- [x] **AC-2** (REQ-019b-07 a 10) Testes de `geom`: o EXTRUDE de um
  círculo, de uma polilinha com arcos e de uma região com furos, pela altura
  e pela Direction; o REVOLVE de um retângulo em torno de cada opção de
  eixo, com 360° e com um ângulo parcial; as recusas com as contagens; os
  perfis apagados, mantidos pela opção e mantidos pela atribuição.
- [x] **AC-3** (REQ-019b-02, 11 a 16, NFR-019b-02) Testes de `geom`: UNION,
  SUBTRACT e INTERSECT de sólidos conhecidos, com os volumes e a validade;
  o resultado em partes e o vazio; a recusa da mistura com regiões; o SLICE
  por cada opção de plano, com um lado e com Both; o FILLETEDGE e o
  CHAMFEREDGE de arestas soltas e pela Chain, com os volumes; as recusas
  do raio grande demais; um passo do desfazer por operação.
- [x] **AC-4** (REQ-019b-17, 23) Testes de `geom` e do `app`: o MASSPROP
  de sólidos contra as fórmulas fechadas, de um e de um conjunto; a recusa
  da mistura; o painel de propriedades.
- [x] **AC-5** (REQ-019b-18 a 22, 30) Testes de `geom` e `render`: as faces
  sombreadas e as arestas, nos dois estilos; as isolinhas de uma esfera,
  de um toro e de um cilindro com furo (quantas, recortadas pelo contorno),
  desenhadas e escolhidas nos dois estilos, e o ISOLINES com as recusas; a escolha pelo clique na face
  e na aresta, pela janela e pelo cruzamento; os snaps nas arestas; as
  transformações e o grip; os comandos que deixam os sólidos de fora.
- [x] **AC-6** (REQ-019b-24, 28, 29) Testes do `app`: os menus e os
  textos; o estilo visual; MESH e uma atribuição com sólidos; a malha
  desatualizada por um sólido novo; os passos do desfazer.
- [x] **AC-7** (REQ-019b-25, 26) Testes de `io`: o projeto com sólidos de
  cada tipo de face salvo e aberto nos dois formatos, idêntico, com os
  volumes de volta; um arquivo da versão 4 aberto e convertido; um da
  versão 6 recusado.
- [ ] **AC-8** (REQ-019b-01 a 30, NFR-019b-04) Roteiro manual: modelar a
  base de um pilar (um bloco com quatro furos por SUBTRACT de cilindros,
  arestas arredondadas), uma peça por REVOLVE de uma região e um perfil
  extrudado num UCS inclinado; cortar com SLICE; medir com o MASSPROP;
  trocar o estilo visual e o número de isolinhas; salvar e reabrir; os 30 FPS com 1 mil sólidos.
- [ ] **AC-9** (REQ-019b-27, NFR-019b-03 a 05) Benchmarks dentro dos
  limites, com os números em `tasks.md`; `geom` sem Qt nem OpenCASCADE nos
  headers; cobertura e CI verdes.

## 6. Fora de escopo

- Superfícies (extrusão e revolução de curvas abertas, PLANESURF, LOFT de
  superfícies) e a conversão entre superfícies, regiões e sólidos.
- SWEEP, LOFT, PRESSPULL, a extrusão pelo caminho (Path) e com ângulo de
  saída (Taper).
- EXPLODE de sólidos (em regiões e superfícies), SECTION, INTERFERE,
  THICKEN, SHELL e a edição de faces (SOLIDEDIT, mover, girar, inclinar e
  afastar faces).
- Grips de forma nas primitivas (mudar o raio ou a altura pelo grip), o
  histórico das primitivas e a escolha de subobjetos (Ctrl+clique) fora do
  FILLETEDGE e do CHAMFEREDGE.
- UCS por face de sólido (Face), estilos visuais além dos dois (Hidden,
  Realistic, X-ray) e linhas ocultas no Wireframe.
- Snaps nas isolinhas.
- Malha dos sólidos e atribuições neles (025, 027, 037).
- Importar e exportar sólidos em STEP, IGES e DXF (020).
- A tradução pt_BR dos textos novos, além dos menus (passada de traduções).

## 7. Requisitos globais relacionados

REQ-G-06 (desfazer e refazer), REQ-G-07 (geometria 2D e 3D no estilo CAD,
por mouse e linha de comando), REQ-G-07b (entrada numérica exata), REQ-G-23
(salvar e reabrir sem perda), e a linha 3D da §3.3 do `product.md`
("extrusão, revolução, primitivas (bloco, cilindro, esfera), operações
booleanas").

## 8. Questões em aberto

Proposta aprovada pelo mantenedor em 2026-12-16:

- [x] **Isolinhas** (REQ-019b-30). A implementação da fase 4
  mostrou que, no Wireframe, a esfera e o toro somem: as faces deles só
  têm costuras e polos, que não são arestas visíveis. O mantenedor pediu
  isolinhas com a densidade escolhida pelo usuário, como o ISOLINES do
  AutoCAD (N por direção de cada face curva, padrão 4, de 0 a 2047, na
  linha de comando e no menu View ▸ Visual Style ▸ Isolines..., guardado
  no projeto e fora do desfazer), nos dois estilos visuais. As faces
  planas não ganham isolinhas.

Propostas aprovadas pelo mantenedor em 2026-12-13:

- [x] **Perfis só fechados, sem superfícies.** Proposta no REQ-019b-09: o
  EXTRUDE e o REVOLVE só fazem sólidos, de regiões e curvas planas
  fechadas; as curvas abertas são recusadas. O AutoCAD faria superfícies,
  que nenhuma feature até a 027 usa; elas vêm quando a casca (035) e a
  malha de superfícies (027) pedirem.
- [x] **Opções do EXTRUDE e do REVOLVE.** Proposta nos REQ-019b-07 e 08:
  altura e Direction; eixo por dois pontos, Object, X, Y e Z, e o ângulo.
  O Path e o Taper ficam de fora (o Path é o SWEEP; o Taper raramente é
  usado em modelos de análise).
- [x] **Booleanas sem mistura.** Proposta no REQ-019b-12: regiões e
  sólidos na mesma booleana são recusados. O AutoCAD os combina à parte
  (regiões com regiões, sólidos com sólidos) no mesmo comando.
- [x] **Sem EXPLODE de sólidos.** Proposta no REQ-019b-22: o AutoCAD
  explode um sólido em regiões (faces planas) e superfícies (curvas); sem
  superfícies aqui, o EXPLODE deixa os sólidos de fora.
- [x] **Formato dos sólidos próprio.** Proposta no REQ-019b-25: o projeto
  descreve a topologia e a geometria exata dos sólidos num formato nosso,
  como o ADR 0017 fez com as regiões, em vez do texto `BRep` do
  OpenCASCADE, que muda entre versões. Como o sólido é guardado em memória
  (dado próprio ou `TopoDS_Shape` atrás de um pimpl) fica para o design,
  num ADR.
- [x] **Dois estilos visuais.** Proposta no REQ-019b-18: Shaded with Edges
  (padrão) e Wireframe, guardados no projeto e fora do desfazer.
