# Requisitos — 018 drafting-measure

Status: aprovado · Data: 2026-12-10

## 1. Contexto e objetivo

Com a 016 e a 017, o desenho tem as entidades e os comandos de edição de um
CAD, mas ainda não diz quanto as coisas medem. O engenheiro precisa conferir
vãos, alturas, ângulos e áreas antes de malhar, e precisa entregar o desenho
cotado. Esta feature dá:

- as medições: DIST e MEASUREGEOM (distância, raio, ângulo e área) e AREA,
  com os resultados na linha de comando, sem mudar o desenho;
- as cotas básicas do AutoCAD como entidades do desenho: linear (horizontal
  e vertical), alinhada, angular, de raio e de diâmetro;
- as cotas **associativas**: presas aos pontos das entidades que medem, elas
  acompanham cada edição (MOVE, grips, TRIM, ROTATE...) no mesmo passo do
  desfazer;
- uma tabela de **estilos de cota** com nome (como a de camadas), com o
  estilo atual e o estilo de cada cota;
- o projeto na versão 3 do formato, que guarda as cotas e os estilos e
  continua abrindo os arquivos da versão 2.

As cotas não fazem parte do modelo: a malha, os snaps e as atribuições as
ignoram. Os dados seguem o DXF (DIMENSION e DIMSTYLE), para a exportação da
020.

Decisões do mantenedor em 2026-12-10: cotas como entidades salvas no
projeto; os cinco tipos acima; cotas associativas; tabela de estilos com
nome.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero medir distâncias, raios, ângulos e áreas
  pelo mouse ou pela linha de comando, para conferir a geometria sem
  desenhar nada.
- **US-2** Como engenheiro, quero cotar o desenho com cotas lineares,
  alinhadas, angulares, de raio e de diâmetro, para documentar as medidas
  do pórtico.
- **US-3** Como engenheiro, quero que as cotas acompanhem a geometria quando
  eu a edito, para que o desenho cotado nunca minta.
- **US-4** Como engenheiro, quero estilos de cota com nome (altura do texto,
  setas, casas decimais), para ajustar a aparência de um conjunto de cotas
  de uma vez.
- **US-5** Como engenheiro, quero salvar e reabrir o desenho cotado, e abrir
  os projetos antigos, sem perder nada.

## 3. Requisitos funcionais (EARS)

### Medição

| ID | Requisito | História |
|----|-----------|----------|
| REQ-018-01 | QUANDO o usuário der DIST (DI) e dois pontos, O sistema DEVE mostrar na linha de comando a distância, os incrementos ΔX, ΔY e ΔZ, o ângulo no plano XY (a partir de +X) e o ângulo com o plano XY. | US-1 |
| REQ-018-02 | O sistema DEVE oferecer MEASUREGEOM (MEA) com as opções Distance, Radius, Angle e Area, repetindo a medição até Esc ou Exit: Distance como o DIST; Radius de um arco, círculo ou trecho em arco de polilinha (o raio e o diâmetro); Angle entre duas linhas, de um arco, ou por vértice e dois pontos; Area como o REQ-018-03. | US-1 |
| REQ-018-03 | QUANDO o usuário der AREA (AA), ou a opção Area da MEASUREGEOM, O sistema DEVE mostrar a área e o perímetro de um polígono dado por pontos ou de uma entidade escolhida (opção Object: círculo, elipse, polilinha com arcos, spline, arco e arco de elipse), e DEVE manter um total com as opções Add e Subtract. | US-1 |
| REQ-018-04 | A área de uma entidade aberta DEVE ser a da figura fechada pela corda entre as pontas, com um aviso. SE os pontos ou a entidade não forem planos, ENTÃO O sistema DEVE recusar a área com uma mensagem. | US-1 |
| REQ-018-05 | As medições NÃO DEVEM mudar o desenho nem entrar no desfazer. Os valores DEVEM sair com as casas decimais do estilo atual e o símbolo da unidade de comprimento do modelo (010), e as áreas com o da unidade ao quadrado. | US-1 |

### Cotas

| ID | Requisito | História |
|----|-----------|----------|
| REQ-018-06 | O sistema DEVE manter no `Drawing` a entidade cota, com ID estável, camada e cor como as outras (016), o tipo, os pontos de definição, a posição da linha de cota, a posição do texto, o estilo e um texto opcional que substitui a medida (com `<>` no lugar do valor medido). | US-2 |
| REQ-018-07 | QUANDO o usuário der DIMLINEAR (DLI), O sistema DEVE pedir a origem da primeira e da segunda linha de chamada (ou Enter para escolher uma linha, um trecho de polilinha ou um arco, cujas pontas viram as origens) e a posição da linha de cota, que escolhe horizontal ou vertical pelo lado do cursor, com as opções Text, Angle (do texto), Horizontal, Vertical e Rotated. | US-2 |
| REQ-018-08 | QUANDO o usuário der DIMALIGNED (DAL), O sistema DEVE fazer a cota paralela às duas origens, com a mesma escolha por objeto e as opções Text e Angle. | US-2 |
| REQ-018-09 | QUANDO o usuário der DIMANGULAR (DAN), O sistema DEVE cotar o ângulo entre duas linhas (ou trechos retos de polilinha), de um arco, de um trecho de círculo por dois pontos, ou por vértice e dois pontos; a posição do arco de cota escolhe qual dos ângulos (até 360°). | US-2 |
| REQ-018-10 | QUANDO o usuário der DIMRADIUS (DRA) ou DIMDIAMETER (DDI) e escolher um arco, um círculo ou um trecho em arco de polilinha, O sistema DEVE cotar o raio (prefixo R) ou o diâmetro (prefixo Ø), com a linha de cota pelo centro e a posição dada pelo cursor. | US-2 |
| REQ-018-11 | A medida de uma cota linear DEVE ser a projeção da distância das origens na direção da cota; a da alinhada, a distância entre as origens no plano da cota; ambas multiplicadas pelo fator de escala linear do estilo. | US-2 |
| REQ-018-12 | Cada cota DEVE ficar num plano: o plano paralelo ao da vista padrão em que foi criada (XY no Top e no Bottom, XZ no Front e no Back, YZ no Left e no Right), pela primeira origem; em outra vista, o plano XY pela primeira origem. Horizontal e vertical DEVEM ser os eixos desse plano como vistos na tela. As origens fora do plano DEVEM ser projetadas nele. | US-2 |
| REQ-018-13 | O sistema DEVE desenhar cada cota com as linhas de chamada (com o afastamento e o prolongamento do estilo), a linha ou o arco de cota, as setas e o texto, no plano da cota, com a altura do texto e o tamanho das setas em unidades do desenho. O texto DEVE ficar legível: nunca de cabeça para baixo nem espelhado, visto do lado da frente do plano. | US-2 |
| REQ-018-14 | SE o texto ou as setas não couberem entre as linhas de chamada, ENTÃO O sistema DEVE pôr as setas para fora e o texto do lado da segunda linha de chamada, ou na posição que o usuário der. | US-2 |
| REQ-018-15 | As cotas DEVEM ser selecionáveis pelo clique, pela janela e pelo cruzamento (pelas linhas e pela caixa do texto), e DEVEM mostrar grips: as origens, a linha de cota e o texto. Arrastar o grip da linha de cota ou do texto DEVE mudar só a posição; arrastar uma origem DEVE mudar a medida. | US-2 |
| REQ-018-16 | MOVE, COPY, ROTATE, SCALE, MIRROR, ERASE, as matrizes e os grips (017) DEVEM valer para as cotas. No MIRROR, o texto DEVE continuar legível. TRIM, EXTEND, OFFSET, FILLET, CHAMFER, JOIN e EXPLODE DEVEM deixar as cotas de fora (nem como arestas), com o número das deixadas. | US-2, US-3 |
| REQ-018-17 | O painel de propriedades DEVE mostrar, para as cotas selecionadas, o tipo, a medida, o estilo e o texto (editáveis), a camada e a cor, e se cada origem está associada. | US-2, US-4 |
| REQ-018-18 | Os snaps, a malha (MESH), a seção desenhada (010) e as atribuições do modelo DEVEM ignorar as cotas; uma atribuição DEVE deixar de fora as cotas da seleção. | US-2 |

### Associatividade

| ID | Requisito | História |
|----|-----------|----------|
| REQ-018-19 | QUANDO uma origem de cota for dada por um snap a um ponto de uma entidade (extremidade, meio, centro, quadrante, interseção, ponto de spline, nó de ponto), ou pela escolha de um objeto, O sistema DEVE associá-la a essa entidade e a esse ponto; uma origem dada sem snap a objeto NÃO DEVE ficar associada. | US-3 |
| REQ-018-20 | QUANDO uma edição (de qualquer comando ou grip, 017) mudar uma entidade a que uma cota está associada, O sistema DEVE recalcular as origens da cota a partir da entidade nova e mover a linha de cota e o texto com elas, no mesmo `DrawingEdit` e no mesmo passo do desfazer. Uma cota cujas origens não mudam NÃO DEVE ser tocada. | US-3 |
| REQ-018-21 | QUANDO a edição dividir ou juntar entidades (TRIM, EXPLODE, JOIN, 017), O sistema DEVE seguir a linhagem (`Derivation`) para achar a entidade que agora tem o ponto associado. | US-3 |
| REQ-018-22 | SE a entidade associada for apagada, ou o ponto associado deixar de existir (o vértice de uma polilinha que perdeu vértices, o centro de algo que virou reta), ENTÃO O sistema DEVE desassociar só essa origem, deixando-a onde estava, e DEVE avisar com o número de cotas desassociadas. | US-3 |
| REQ-018-23 | QUANDO cotas forem copiadas junto com as entidades a que estão associadas (COPY, ROTATE e SCALE com Copy, MIRROR sem apagar, as matrizes), O sistema DEVE associar cada cópia às cópias dessas entidades; uma cópia sem as suas entidades DEVE sair desassociada. | US-3 |
| REQ-018-24 | QUANDO o usuário mover uma origem pelo grip, O sistema DEVE refazer a associação dela pelo snap do ponto novo (ou desfazê-la, sem snap). DIMREASSOCIATE (DRE) DEVE associar de novo as origens escolhidas e DIMDISASSOCIATE (DDA) DEVE desassociar as cotas escolhidas. | US-3 |

### Estilos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-018-25 | O sistema DEVE manter no `Drawing` uma tabela de estilos de cota com IDs estáveis e o estilo atual, com o estilo "Standard" sempre presente. Cada estilo DEVE ter o nome, a altura do texto, o tamanho das setas, o afastamento e o prolongamento das linhas de chamada, o espaço entre o texto e a linha de cota, as casas decimais das medidas lineares e dos ângulos, o fator de escala linear, o prefixo e o sufixo, e se o texto fica sobre a linha de cota ou no meio dela. | US-4 |
| REQ-018-26 | O comando DIMSTYLE (D), e o menu, DEVEM mostrar um painel para criar, renomear, apagar e tornar atual um estilo e mudar os seus valores. Cada mudança DEVE ser um passo do desfazer, e as cotas do estilo DEVEM ser redesenhadas com os valores novos. | US-4 |
| REQ-018-27 | SE o usuário tentar apagar o "Standard", o estilo atual ou um estilo usado por alguma cota, ou dar a um estilo um nome que já existe ou vazio, ou um valor fora do intervalo (altura e setas > 0, casas decimais de 0 a 8, fator > 0), ENTÃO O sistema DEVE recusar com uma mensagem e nada mudar. | US-4 |
| REQ-018-28 | Uma cota nova DEVE usar o estilo atual; a troca do estilo de cotas selecionadas, pelo painel de propriedades, DEVE ser um passo do desfazer. | US-4 |

### Arquivo e integração

| ID | Requisito | História |
|----|-----------|----------|
| REQ-018-29 | O projeto (014) DEVE passar à versão 3 do formato, nos dois formatos (binário e texto), com as cotas (tipo, pontos, posições, estilo, texto, camada, cor e as associações), a tabela de estilos e o estilo atual. Salvar, abrir e salvar de novo DEVE dar o mesmo arquivo. | US-5 |
| REQ-018-30 | QUANDO o usuário abrir um projeto da versão 2, O sistema DEVE convertê-lo em memória para a versão 3, com só o estilo "Standard" e nenhuma cota. SE o arquivo for de uma versão mais nova, ENTÃO O sistema DEVE recusá-lo como hoje (014). | US-5 |
| REQ-018-31 | As cotas, os estilos, os comandos e as medições DEVEM ficar no módulo `geom`, sem Qt nem GPU, com testes automáticos; o desenho delas fica no `render`, e os painéis no `app`. | US-2, US-4 |
| REQ-018-32 | Os comandos novos DEVEM estar nos menus (um menu Dimension com Linear, Aligned, Angular, Radius, Diameter, Reassociate, Disassociate e Dimension Style; Tools ▸ Inquiry com Distance, Radius, Angle e Area) e na linha de comando, com os textos por `tr()`. Os nomes e atalhos dos comandos ficam em inglês; a tradução pt_BR vai para a passada de traduções. | US-1, US-2 |
| REQ-018-33 | A criação, a edição pelos grips e a troca de estilo ou de texto de uma cota DEVEM ser passos do desfazer, e uma mudança só das cotas NÃO DEVE deixar a malha desatualizada (009). | US-2, US-3 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-018-01 | As medições e as medidas das cotas DEVEM bater com as fórmulas fechadas a 1e-12 relativo (distâncias, ângulos, raios, áreas e perímetros de polígonos, círculos, arcos e polilinhas com arcos); as áreas de elipse e spline a 1e-9 relativo; também longe da origem (1e6), com 1e-9 × a diagonal. | Testes de `geom` |
| NFR-018-02 | Num desenho de 100 mil trechos com 10 mil cotas associativas, a atualização das cotas DEVE somar no máximo 10 ms a uma edição de uma entidade e 500 ms a um MOVE de todas as entidades. | Benchmark em Release |
| NFR-018-03 | Com 100 mil trechos e 10 mil cotas, o viewport DEVE manter ≥ 30 FPS na órbita (NFR-005-02), e montar a geometria das cotas DEVE levar no máximo 200 ms. | Benchmark em Release; roteiro manual |
| NFR-018-04 | A cobertura de linhas de `geom` DEVE seguir em pelo menos 80%. | Job de cobertura no CI |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-018-01 a 05, NFR-018-01) Testes de `geom`: DIST,
  MEASUREGEOM e AREA pela sessão, com os valores contra as fórmulas
  fechadas; a área com Add e Subtract; a entidade aberta com o aviso; a
  recusa fora do plano; nenhum passo no desfazer.
- [x] **AC-2** (REQ-018-06 a 12) Testes de `geom`: os cinco tipos de cota
  pela sessão, por pontos e por objeto, com as opções; as medidas contra as
  fórmulas; o plano pela vista; o texto substituído com `<>`.
- [x] **AC-3** (REQ-018-13 a 15) Testes de `geom` e `render`: a geometria de
  cada cota (linhas, setas, texto) no plano, legível nas seis vistas e
  espelhada; as setas para fora quando não cabem; a seleção pelo clique,
  pela janela e pelo cruzamento; os grips.
- [x] **AC-4** (REQ-018-16 a 24) Testes de `geom`: uma cota associada às
  pontas de uma linha segue o MOVE, o grip, o ROTATE, o SCALE e o TRIM, no
  mesmo passo do desfazer; segue a linhagem do EXPLODE e do JOIN; perde só a
  origem cuja entidade foi apagada, com o aviso; as cópias se associam às
  cópias; os comandos de corte deixam as cotas de fora.
- [x] **AC-5** (REQ-018-25 a 28) Testes de `geom` e do `app`: criar,
  renomear, apagar e tornar atual um estilo, com as recusas; uma mudança de
  estilo redesenha as cotas e se desfaz.
- [x] **AC-6** (REQ-018-29, 30) Testes de `io`: o projeto com cotas e
  estilos salvo e aberto nos dois formatos, idêntico; um arquivo da versão 2
  aberto e convertido; um da versão 4 recusado.
- [x] **AC-7** (REQ-018-17, 18, 32, 33) Testes do `app`: os menus e os
  textos; o painel de propriedades das cotas; MESH, os snaps e uma
  atribuição ignoram as cotas; uma cota nova não desatualiza a malha.
- [ ] **AC-8** (REQ-018-01 a 33, NFR-018-03) Roteiro manual: cotar um
  pórtico 3D nas vistas Front e Top, editar a geometria e ver as cotas
  seguirem, trocar o estilo, salvar e reabrir; os 30 FPS com 10 mil cotas.
- [x] **AC-9** (REQ-018-31, NFR-018-02 a 04) Benchmarks dentro dos limites,
  com os números em `tasks.md`; `geom` sem Qt nem OpenCASCADE nos headers;
  cobertura e CI verdes.

## 6. Fora de escopo

- Cotas ordenadas, de linha de base e contínuas (DIMBASELINE,
  DIMCONTINUE), de comprimento de arco, de raio quebrado, chamadas
  (LEADER, MLEADER), tolerâncias e unidades alternativas.
- Entidades de texto (TEXT, MTEXT), hachuras e blocos (roadmap: pós-1.0).
- EXPLODE de cotas, DIMSPACE, DIMBREAK e escalas de anotação.
- Formatos de unidade arquitetônico, fracionário e de engenharia; ângulos em
  graus, minutos e segundos, grados ou radianos (só graus decimais).
- Associação a pontos da malha ou dos resultados; cotas no modelo de
  análise.
- Importar e exportar cotas em DXF (020).
- Planos de cota quaisquer (UCS): ficam para a 019, que traz os planos de
  trabalho.

## 7. Requisitos globais relacionados

REQ-G-06 (desfazer e refazer), REQ-G-07 (desenho no estilo CAD, por mouse e
linha de comando, com snaps), REQ-G-07b (entrada numérica exata), e a
medição da §3.3 do `product.md` ("Distância, ângulo, área, cotas
básicas").

## 8. Questões em aberto

- [x] **Plano das cotas em 3D antes da 019.** Proposta no REQ-018-12: o
  plano da vista padrão em que a cota foi criada, pela primeira origem (XY
  em vistas não padrão). Alternativa: sempre o XY, como o AutoCAD sem UCS,
  mas então os pilares de um pórtico 3D não se cotam na vista Front. Aprovado em 2026-12-10.

- [x] **Cópias associadas** (REQ-018-23). Proposta: a cópia se associa às
  cópias das suas entidades quando elas são copiadas no mesmo comando.
  Alternativa mais simples: toda cópia sai desassociada. Aprovado em 2026-12-10.

- [x] **Origens dadas pela interseção** (REQ-018-19). Proposta: a origem
  presa a uma interseção guarda as duas entidades e é recalculada como a
  interseção mais próxima da anterior; se deixa de existir, desassocia
  (REQ-018-22). Aprovado em 2026-12-10.

- [x] **Limites dos NFR-018-02 e 03** (10 ms, 500 ms e 200 ms). Proposta:
  manter assim; o design pode revê-los depois de medir, com a aprovação do
  mantenedor. Aprovado em 2026-12-10.
