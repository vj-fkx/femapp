# femapp

Aplicativo desktop de análise por elementos finitos, em C++20, com interface
Qt 6 e renderização por GPU. Multiplataforma: Windows, macOS e Linux.

Estado atual: esqueleto do projeto (versão 0.1.0). O plano completo está em
[specs/roadmap.md](specs/roadmap.md).

## Pré-requisitos

| Ferramenta | Versão |
|------------|--------|
| Compilador C++20 | MSVC 2022, Apple Clang 15+, GCC 12+ ou Clang 16+ |
| CMake | 3.25 ou mais novo |
| Ninja | qualquer versão recente |
| Git | qualquer versão recente |
| vcpkg | com a variável de ambiente `VCPKG_ROOT` apontando para ele |
| Qt | 6.7 ou mais novo (o CI usa a 6.8.3), componentes Core, Gui, Widgets e Linguist Tools, mais o módulo adicional Qt Shader Tools |

As demais dependências (Eigen, spdlog, Catch2, OpenCASCADE) são baixadas e
compiladas pelo vcpkg na primeira configuração. **A primeira vez demora**: o
OpenCASCADE leva cerca de 40 minutos. Depois disso o vcpkg reutiliza o cache.

### Windows

- Visual Studio 2022 com a carga "Desenvolvimento para desktop com C++" (traz
  MSVC, CMake, Ninja e vcpkg).
- Qt para `msvc2022_64`, pelo instalador oficial ou com
  `aqt install-qt windows desktop 6.8.3 win64_msvc2022_64 -m qtshadertools -O C:\Qt`.
- Use o **Developer PowerShell for VS 2022** (ou abra a pasta no Visual Studio /
  VS Code), que já define o compilador e o `VCPKG_ROOT`.
- Clone o repositório em um **caminho curto** (por exemplo `C:\dev\femapp`). O
  vcpkg compila as dependências dentro de `build/`, e caminhos longos estouram
  o limite de 260 caracteres do Windows.

### macOS

- Xcode Command Line Tools, CMake e Ninja (`brew install cmake ninja`).
- vcpkg clonado e `VCPKG_ROOT` definido.
- Qt para macOS (instalador oficial ou `aqt`), com o módulo Qt Shader Tools.

### Linux (Ubuntu 22.04+)

- `sudo apt install build-essential cmake ninja-build git curl zip unzip tar pkg-config`
- Bibliotecas de sistema para o OpenCASCADE e o Qt:
  `sudo apt install libgl1-mesa-dev libx11-dev libxext-dev libxi-dev libxmu-dev libxkbcommon-dev libfontconfig1-dev`
- vcpkg clonado e `VCPKG_ROOT` definido.
- Qt (instalador oficial ou `aqt`), com o módulo Qt Shader Tools.

## Compilar, testar e executar

Informe ao CMake onde está o Qt, pela variável de ambiente `CMAKE_PREFIX_PATH`:

```powershell
$env:CMAKE_PREFIX_PATH = "C:\Qt\6.8.3\msvc2022_64"      # Windows (PowerShell)
```

```bash
export CMAKE_PREFIX_PATH=$HOME/Qt/6.8.3/gcc_64          # Linux (macOS: .../macos)
```

Depois:

```bash
cmake --preset dev
```

```bash
cmake --build --preset dev
```

```bash
ctest --preset dev
```

Um dos testes (`femapp_smoke`) abre a janela principal por um instante. Em um
Linux sem tela, rode os testes sob um servidor gráfico virtual:
`xvfb-run -a ctest --preset dev`.

O executável fica em `build/dev/bin/` (no macOS, dentro de `femapp.app`):

```bash
build/dev/bin/femapp
```

Opções de linha de comando:

| Opção | Efeito |
|-------|--------|
| `<projeto.femapp>` ou `<projeto.femapp.json>` | Abre o projeto |
| `<arquivo.msh>` | Importa a malha do Gmsh (formato 4.1, ASCII ou binário) ao abrir; com um projeto também, só o projeto é aberto |
| `--version` | Imprime a versão e sai |
| `--smoke-test` | Abre a janela principal e fecha sozinho (usado nos testes) |

Malhas também podem ser abertas em Arquivo ▸ Importar malha (Ctrl+I) ou
arrastando o arquivo `.msh` para a janela. Um projeto arrastado para a
janela é aberto.

O programa abre em inglês. Para usá-lo em português, escolha Tools ▸ Language ▸
Português (Brasil) e abra o femapp de novo. Os nomes dos comandos digitados são os
mesmos nos dois idiomas.

Mouse no viewport:

| Ação | Efeito |
|------|--------|
| Botão do meio + arrastar | Desloca a vista (pan) |
| Shift + botão do meio + arrastar | Gira em torno da parte da malha em vista |
| Roda | Zoom em torno do ponto sob o cursor |
| Clique esquerdo | Seleciona um item (Editar ▸ Selecionar escolhe os tipos: elementos, faces, arestas, nós) |
| Arrastar da esquerda para a direita | Janela: seleciona o que está inteiro dentro |
| Arrastar da direita para a esquerda | Cruzamento: seleciona o que está dentro ou toca o retângulo |
| Shift + clique ou arrasto | Retira da seleção |
| Esc ou clique fora da malha | Limpa a seleção (sem comando ativo) |

Desenho (features 005 e 016), pela linha de comando na parte de baixo da
janela ou pelos menus Draw e Modify. Os comandos ficam em inglês, como no
AutoCAD:

| Comando | Atalho | Efeito |
|---------|--------|--------|
| `POINT` | `PO` | Pontos |
| `LINE` | `L` | Linhas; opções `U` (desfazer o último trecho) e `C` (fechar) |
| `PLINE` | `PL` | Uma polilinha; opções `U`, `C` e `A` (trechos em arco; `L` volta às retas, `S` dá o segundo ponto do arco) |
| `CIRCLE` | `C` | Círculo pelo centro e o raio (`D`: diâmetro), ou `3P` e `2P` |
| `ARC` | `A` | Arco por três pontos, ou com `C` (centro), `E` (fim), `A` (ângulo), `L` (corda), `D` (direção) e `R` (raio) |
| `ELLIPSE` | `EL` | Elipse pelas pontas de um eixo e a metade do outro; `C` começa pelo centro e `A` faz um arco de elipse |
| `RECTANG` | `REC` | Retângulo por dois cantos (uma polilinha fechada) |
| `POLYGON` | `POL` | Polígono regular de 3 a 1024 lados, inscrito (`I`) ou circunscrito (`C`), ou pelo lado (`E`) |
| `SPLINE` | `SPL` | Spline por pontos de passagem ou de controle (`M`), com o grau (`D`), `U` e `C`; Enter encerra |
| `LAYER` | `LA` | Mostra o painel de camadas |
| `MOVE` | `M` | Move os objetos selecionados (ponto base e segundo ponto) |
| `COPY` | `CO` | Copia, quantas vezes quiser, até Enter |
| `ERASE` | `E` ou Delete | Apaga os objetos selecionados |
| `ROTATE` | `RO` | Gira em torno de um ponto base; `C` (cópia) e `R` (referência) |
| `SCALE` | `SC` | Escala a partir de um ponto base; `C` e `R` |
| `MIRROR` | `MI` | Espelha por uma linha, mantendo ou apagando os originais |
| `OFFSET` | `O` | Paralela a uma distância ou passando por um ponto (`T`) |
| `TRIM` | `TR` | Apara até as arestas escolhidas (Enter: todas), por clique ou cerca (`F`) |
| `EXTEND` | `EX` | Estende até as arestas escolhidas, por clique ou cerca |
| `FILLET` | `F` | Concordância de raio dado entre duas entidades, ou nos cantos de uma polilinha (`P`) |
| `CHAMFER` | `CHA` | Chanfro por duas distâncias ou distância e ângulo, também em polilinhas |
| `ARRAYRECT` | `AR` | Matriz de colunas, linhas e níveis, ou pela célula de dois pontos |
| `ARRAYPOLAR` | `AP` | Matriz em torno de um centro, com o ângulo e se as cópias giram |
| `EXPLODE` | `X` | Separa polilinhas em retas e arcos |
| `JOIN` | `J` | Une retas colineares, arcos do mesmo círculo e trechos que se tocam |
| `DIST` | `DI` | Distância entre dois pontos, com os deltas e os ângulos |
| `MEASUREGEOM` | `MEA` | Distância (`D`), raio (`R`), ângulo (`A`) ou área (`AR`) |
| `AREA` | `AA` | Área e perímetro por cantos ou de um objeto (`O`); `A` soma e `S` subtrai |
| `DIMLINEAR` | `DLI` | Cota horizontal ou vertical (`H`, `V`, `R` gira), pelo cursor; Enter escolhe um objeto |
| `DIMALIGNED` | `DAL` | Cota paralela às duas origens; `T` muda o texto e `A` o ângulo dele |
| `DIMANGULAR` | `DAN` | Cota de ângulo entre duas linhas, de um arco ou de três pontos |
| `DIMRADIUS` / `DIMDIAMETER` | `DRA` / `DDI` | Cota de raio ou diâmetro de um arco ou círculo |
| `DIMREASSOCIATE` / `DIMDISASSOCIATE` | `DRE` / `DDA` | Associa de novo as origens de cotas, ou as solta |
| `DIMSTYLE` | `D` | Mostra o painel de estilos de cota |
| `UCS` | — | Sistema de coordenadas do usuário: `W` (World), `O` (origem), `3P` (três pontos), `OB` (objeto), `V` (vista), `X`/`Y`/`Z` (gira em torno do eixo), `ZA` (eixo Z), `P` (anterior) e `NA` (com nome: salvar, restaurar, apagar, `?` lista) |
| `PLAN` | — | Vista de planta do UCS atual (`C`), do World (`W`) ou de um UCS com nome (`NA`) |
| `REGION` | `REG` | Regiões dos laços fechados escolhidos, com os furos; `K` escolhe se as origens ficam |
| `UNION` / `SUBTRACT` / `INTERSECT` | `UNI` / `SU` / `IN` | Booleanas de regiões coplanares ou de sólidos (não dos dois juntos) |
| `MASSPROP` | — | Área, perímetro, centroide, momentos e eixos principais de regiões; massa, volume, área, centroide, inércias e eixos principais de sólidos |
| `BOX` / `WEDGE` | — / `WE` | Bloco ou cunha por dois cantos e a altura; `C` no primeiro canto (centro da base), `C` (cubo) e `L` (comprimento e largura) no segundo |
| `CYLINDER` / `CONE` | `CYL` / — | Cilindro ou cone pelo centro da base, o raio (`D`: diâmetro) e a altura; `A` (ponta do eixo), `T` (raio do topo, no cone) |
| `SPHERE` / `TORUS` | — / `TOR` | Esfera pelo centro e o raio; toro pelo centro, o raio e o raio do tubo |
| `EXTRUDE` / `REVOLVE` | `EXT` / `REV` | Sólidos de perfis fechados (curvas ou regiões): extrusão por uma altura ou direção (`D`); revolução em torno de um eixo (`O`, `X`, `Y`, `Z`) por um ângulo. As curvas abertas dão superfícies; `MO` (Mode) escolhe `Solid` ou `Surface` para os perfis fechados (feature 027) |
| `EDGESURF` | — | Superfície de Coons entre quatro curvas que se encontram pelas pontas (as curvas ficam) |
| `PLANESURF` | — | Superfície plana por dois cantos no plano de trabalho, ou de regiões e curvas planas fechadas (`O`) |
| `EXTRACTFACES` | — | Copia as faces clicadas de sólidos como superfícies (uma por grupo de faces ligadas) |
| `SLICE` | `SL` | Corta sólidos por um plano (3 pontos, `O` objeto, `XY`/`YZ`/`ZX`), mantendo um lado ou os dois (`B`) |
| `FILLETEDGE` / `CHAMFEREDGE` | — | Arredonda ou chanfra as arestas escolhidas (`C`: cadeia tangente); `R` raio, `D` distâncias |
| `ISOLINES` | — | Número de isolinhas por direção nas faces curvas dos sólidos, de 0 a 2047 |
| `UNDO` / `REDO` | Ctrl+Z / Ctrl+Y | Desfaz e refaz um comando inteiro |
| `MESH` | `ME` | Gera a malha de barras, regiões, sólidos e superfícies do desenho (features 009, 021, 026 e 027) |
| `MESHREGION` | `MR` | Opções de malha das regiões: método (`M`: `F`ree ou `S`tructured), tamanho (`S`, ou `A`uto), cantos (`C`, ou `A` para os automáticos), divisões (`D`) e elemento (`T`: `Q`uad ou `T`ri) |
| `MESHSOLID` | `MSO` | Opções de malha dos sólidos: tamanho (`S`), elemento (`E`: `H`exahedra ou `P`risms), método da face de partida (`M`), camadas (`L`), graduação (`G`), modo de varredura (`W`) e tipo (`T`: varredura, só a pele, `Surface`, ou tetraedros, `Tetrahedra`) |
| `MESHORDER` | — | Ordem dos elementos do `MESH`: `L`inear ou `Q`uadrática (028); `F`amily: `S`erendipity ou `L`agrange (029) |
| `MESHSURFACE` | `MSU` | Opções de malha das superfícies: tamanho (`S`, ou `A`uto), elemento (`E`: `T`ri ou `Q`uad) e método (`M`: `F`ree ou `S`tructured) |
| `MESHSWEEP` | `MSW` | Varredura das regiões: extrusão (`E`), revolução (`R`), camadas (`L`), graduação (`G`) ou nenhuma (`X`) |

Pontos digitados: `x,y` ou `x,y,z` (absoluto), `@dx,dy[,dz]` (relativo ao
último ponto), `d<ângulo` e `@d<ângulo` (polar, ângulo em graus a partir de
+X), ou só uma distância, na direção do cursor; `#x,y` é absoluto mesmo
com um ponto anterior. Decimal com ponto. Enter ou Espaço repetem o último
comando; Esc ou o botão direito cancelam; Tab completa o nome; as setas
percorrem o histórico.

Teclas do desenho (menu Tools e botões na barra de status):

| Tecla | Efeito |
|-------|--------|
| F3 | Snap a objetos; os modos ficam em Tools ▸ Object Snap Modes: extremidade, meio, interseção e centro ligados, perpendicular, tangente e mais próximo desligados |
| F8 | Modo ortogonal (desliga o polar) |
| F9 | Encaixe na grade |
| F10 | Rastreamento polar, nos múltiplos do incremento (desliga o ortogonal) |
| F12 | Entrada dinâmica: caixas junto ao cursor; Tab trava o valor e passa à próxima caixa, Enter aceita, Esc limpa e depois cancela |

Grips (feature 017): as entidades selecionadas mostram quadrados nas pontas,
no meio, nos vértices, no centro e nos quadrantes. Sem comando, um clique
num deles o deixa vermelho e o arrasta (Stretch); Enter ou Espaço passam
por Move, Rotate, Scale e Mirror, com as opções Base point, Copy, Reference
e Exit. Cada edição se desfaz com Ctrl+Z. Quando uma edição divide ou une
barras do modelo, as atribuições (seção, apoios, cargas) seguem as peças no
mesmo passo do desfazer, e a linha de comando avisa o que precisa ser
conferido.

O passo da grade, a abertura do snap, os modos e o incremento polar ficam em
Tools ▸ Drafting Settings. No macOS, F10 e F12 podem pedir a tecla Fn. O
mouse marca pontos no plano de trabalho: o XY do UCS atual ou, no World, o
plano da vista padrão (Top, Front, Right...). Editar ▸ Alvo da seleção escolhe se a
seleção sem comando pega o desenho ou a malha.

O painel Layers (comando `LAYER` ou Draw ▸ Layers) cria, apaga e torna
atual uma camada, e muda o nome, a cor e se ela está visível ou bloqueada;
tudo isso se desfaz com Ctrl+Z. As entidades novas vão para a camada atual.
As camadas bloqueadas aparecem esmaecidas e ficam fora da seleção; as
invisíveis somem da tela e dos snaps. Com entidades selecionadas, o painel
de propriedades mostra o tipo, a forma e o comprimento, e muda a camada e a
cor delas.

Cotas e medições (feature 018), pelo menu Dimension e por Tools ▸ Inquiry.
Uma cota fica no plano da vista padrão em que foi feita (Top, Front,
Right...; fora delas, no XY). Feita com snaps, ela fica associada aos
objetos: um MOVE, um grip, um TRIM, um EXPLODE ou um JOIN a levam junto, e
uma cópia do objeto com a cota leva a cota associada à cópia; quando o
ponto deixa de existir, a cota se solta e a linha de comando avisa. O
painel Dimension Styles (`DIMSTYLE`) cria, apaga e torna atual um estilo e
muda os valores dele (altura do texto, setas, casas, escala, prefixo e
sufixo); as cotas do estilo são redesenhadas no mesmo passo do desfazer.
As medições usam as casas do estilo atual e a unidade de comprimento do
modelo. O painel de propriedades mostra a medida e muda o estilo e o texto
das cotas selecionadas ("<>" é a medida). As cotas não entram na malha nem
nas atribuições, e criá-las ou editá-las não desatualiza a malha nem os
resultados. Os projetos passam à versão 3 do formato; os da versão 2 abrem
normalmente.

UCS e regiões (feature 019), por Tools ▸ UCS, View ▸ Plan View, Draw ▸
Region, Modify ▸ Booleans e Tools ▸ Inquiry ▸ Region/Mass
Properties. O UCS atual muda as coordenadas digitadas (`*x,y,z` é no
World), as mostradas na barra de status e o plano onde o mouse desenha; o
ícone do UCS fica na origem dele, ou no canto inferior direito quando ela
sai da tela. Mudar o UCS não entra no desfazer; `UCS P` volta aos
anteriores. O painel UCS (Tools ▸ UCS ▸ Named UCS...) lista o World e os
UCS com nome, torna um atual, muda o nome e apaga (com Ctrl+Z). O `PLAN`
olha o plano XY do UCS de frente, com o X para a direita. O `REGION`
transforma laços fechados e planos de linhas, polilinhas e curvas em
regiões preenchidas, com os laços de dentro como furos, e diz quantos
objetos ficaram de fora e por quê; as linhas que já têm atribuições do
modelo ficam no desenho. As regiões aceitam snaps, MOVE, ROTATE, MIRROR,
SCALE, os grips e o `EXPLODE` (volta às curvas); o painel de propriedades
mostra área, perímetro, furos e centroide. Elas não entram na malha nem
nas atribuições. Os projetos passam à versão 4 do formato; os da versão 3
abrem normalmente. O `bench_regions` mede o REGION e as booleanas:
`build/release/bin/bench_regions`.

Sólidos (feature 019b), por Draw ▸ Solids, Modify ▸ Solid Editing, Modify
▸ Booleans e View ▸ Visual Style. As primitivas ficam no plano de trabalho
do UCS atual; o EXTRUDE e o REVOLVE usam curvas fechadas planas e regiões
como perfis, dizem quantos objetos ficaram de fora e por quê, e mantêm os
perfis que têm atribuições do modelo. As booleanas, o SLICE, o FILLETEDGE
e o CHAMFEREDGE são passos do desfazer; as arestas escolhidas ficam
realçadas até o Enter. Os sólidos são desenhados sombreados com as arestas
(Shaded with Edges, o padrão) ou só pelas arestas (Wireframe), com as
isolinhas nas faces curvas; o estilo e o número de isolinhas são salvos no
projeto e não entram no desfazer. Eles aceitam snaps nas arestas, MOVE,
COPY, ROTATE, MIRROR, SCALE, as matrizes, o ERASE e o grip do centroide; o
painel de propriedades mostra volume, área, faces e centroide. Desde
a feature 026 eles também são malhados e recebem atribuições. Os projetos passam à versão 5 do
formato; os da versão 4 abrem normalmente. O `bench_solids` mede as
booleanas, o arredondamento, um projeto de 1 mil sólidos e a geometria de
tela deles: `build/release/bin/bench_solids`.

O `MESH` pede o tamanho dos elementos (Enter: um elemento por trecho, o que
basta para as vigas exatas) e gera a malha do desenho inteiro fora da thread
da interface. As linhas, polilinhas e curvas viram barras, os pontos viram nós, e os
nós coincidentes se fundem. As linhas se dividem onde outra termina no meio
delas (nó em T), onde se cruzam e onde há um ponto sobre elas. Os arcos,
círculos, elipses e splines são divididos ao longo da curva, e uma curva
fechada fica com pelo menos três elementos. Linhas
sobrepostas são recusadas. A malha aparece com o desenho, o relatório vai
para a linha de comando, e uma edição depois da malha avisa que ela ficou
desatualizada. Cada entidade vira um grupo da malha chamado `entity <id>`. O `bench_line_mesh` mede a
geração de um pórtico com cerca de 100 mil trechos:
`build/release/bin/bench_line_mesh`.

Desde a feature 021 o `MESH` também gera a malha estruturada das regiões
sem furos, de `Quad4` (ou `Tri3`), pela interpolação transfinita. Os cantos
saem sozinhos (vértices com giro de 30° ou mais; uma região precisa de 3 ou
4) ou são escolhidos no `MESHREGION`, que também fixa as divisões e o tipo
de elemento; as mesmas opções aparecem no painel de propriedades. O tamanho
digitado no `MESH` vale para as regiões; regiões vizinhas casam as divisões
do lado comum, e as barras sobre uma borda dividem os nós com ela. O
relatório lista cada região, as que ficaram de fora e por quê; o Esc
cancela uma geração em andamento. Os projetos passam à versão 6 do formato.
O `bench_transfinite` mede 1 milhão de `Quad4`:
`build/release/bin/bench_transfinite`.

Desde a feature 022 a malha padrão de uma região é a livre: triângulos de
Delaunay refinados (ângulo mínimo de 20°), ou só quadriláteros com `Quad`,
para qualquer forma, com furos e lados curvos. O tamanho vem do `MESH`, do
`MESHREGION` (opção `S`, ou `Auto`) ou do painel, e afina sozinho perto de
furos, curvas e partes estreitas. O método `Structured` (opção `M`) mantém a
malha da 021; uma região que não cabe nela cai para a livre, com o motivo no
relatório. Barras e pontos dentro de uma região viram arestas e nós da malha.
Os projetos passam à versão 7 do formato (os da 021 abrem como estruturados).
O `bench_delaunay` mede a malha livre: `build/release/bin/bench_delaunay`.

Desde a feature 023 o programa mede a qualidade de toda malha, gerada ou
importada: jacobiano escalado, razão de aspecto e ângulos mínimo e máximo.
View ▸ Color ▸ By Quality pinta a malha pela métrica escolhida em View ▸
Mesh Quality ▸ Metric, com legenda; Highlight Poor Elements destaca os
elementos além do limite (os invertidos sempre). O painel Mesh Quality
mostra o histograma, as estatísticas e os limites (guardados nas
configurações do programa), seleciona os ruins e enquadra o pior. Um elemento
selecionado mostra as métricas no painel de propriedades. O MESH mostra a
etapa e a porcentagem na barra de status, com o botão Cancel, e o relatório
traz o pior valor de cada métrica. O `bench_quality` mede o cálculo:
`build/release/bin/bench_quality`.

### O modelo (menu Model)

Sobre o desenho ou a malha, o menu **Model** prepara a análise (feature
010). Cada mudança pode ser desfeita com Ctrl+Z, misturada às do desenho.

- **Unidades**: Model ▸ Units… escolhe entre N-m, kN-m, N-mm, kgf-cm e lbf-in.
  O sistema corrente aparece na barra de status. Trocar de sistema converte
  os valores do modelo; o desenho fica como está, lido na nova unidade de
  comprimento.
- **Materiais e seções**: New material… copia um material da biblioteca, por
  norma (Eurocódigos, ABNT NBR 6118 e 8800, ACI 318, AISC 360), ou cria um vazio. New section… cria uma
  seção genérica, paramétrica, de paredes finas ou um polígono maciço a
  partir das polilinhas fechadas selecionadas. O painel Properties mostra as
  propriedades calculadas e o desenho da seção.
- **Atribuições**: Assign bars…, Beam details ▸ … e Supports ▸ … valem para a
  seleção do viewport (linhas e pontos do desenho, ou elementos e nós da
  malha). Sem seleção, o diálogo oferece os grupos da malha. Uma atribuição
  nova sobre o mesmo alvo substitui a anterior.
- **Casos e combinações**: Load cases… cria, ativa e classifica os casos pela
  norma e pela categoria da ação, com os ψ. Add load ▸ … põe uma carga no
  caso ativo. New combination… soma casos com fatores. Uma combinação ativa
  pode ser analisada como um caso.
- **Símbolos**: os apoios e as cargas do caso ativo aparecem no viewport,
  com tamanho constante na tela. Show symbols liga e desliga os símbolos;
  Show local axes mostra os eixos das barras selecionadas ou de todas.
- **Conferência**: Check model lista num dock os problemas e os avisos. Um
  clique seleciona o item na árvore, ou realça os elementos e nós de um
  problema da análise.

A árvore Model, à esquerda, mostra tudo isso e a malha. Um duplo clique ativa
um caso, e o menu de contexto renomeia, duplica, copia cargas e apaga.

### Regiões planas: elasticidade 2D

Desde a feature 024, as regiões malhadas no plano XY são analisadas como
chapas (estado plano de tensão, com a espessura), seções longas (estado plano
de deformação) ou peças de revolução (axissimétrico: x é o raio, y o eixo).
Model ▸ Assign Plane Regions… dá o material, o estado, a espessura e a
formulação do quadrilátero (modos incompatíveis, o padrão, ou bilinear). Model
▸ Pick Region or Surface Edges escolhe bordas de região no viewport (Shift ou Ctrl
acrescenta; Enter confirma), onde entram a pressão e a tração (Add load ▸ Edge
Pressure/Edge Traction, uniformes ou lineares), os apoios e as molas de borda
(Springs ▸ Edge Spring); Springs ▸ Nodal Spring põe molas em pontos e nós. A
carga numa borda é guardada pela borda, não pela malha: ela vai para a malha
de cada análise, e continua valendo depois de um novo MESH. Linhas
desenhadas sobre uma borda, sem atribuição de barra, só servem de alvo. Vigas
e treliças 2D podem partilhar nós com uma chapa (um enrijecedor). Nos
resultados, o dock oferece σx, σy, τxy, σz, as principais, von Mises,
Tresca e as deformações (σr, σz, τrz, σθ no axissimétrico), com média nos
nós (sem misturar atribuições) ou por elemento; um clique num elemento
mostra os valores ali. O painel de resultados ganha as tabelas de tensões
e de forças nas molas. Os projetos passam à versão 8 do formato. O
`bench_elasticity_2d` mede a análise: `build/release/bin/bench_elasticity_2d`.

### Sólidos: elasticidade 3D

Desde a feature 025, as malhas 3D importadas (`Tet4`, `Wedge6`, `Pyramid5`,
`Hex8`) são analisadas como sólidos elásticos. Model ▸ Assign Solids… dá o
material e a formulação do hexaedro (modos incompatíveis, o padrão, ou
trilinear) a grupos de volume ou a elementos escolhidos; os elementos 3D sem
atribuição ficam de fora com um aviso. Model ▸ Pick Mesh Faces escolhe faces
da malha no viewport (Shift ou Ctrl acrescenta; Enter confirma, Esc
cancela); com Extend Face Pick by Angle ligado, um clique pega também as
faces vizinhas cujas normais não se afastam mais que o ângulo de Face Pick
Angle… (30° por padrão). Nas faces escolhidas, ou nos grupos de superfície
da malha, entram a pressão e a tração uniformes (Add load ▸ Face
Pressure/Face Traction), as molas de face (Springs ▸ Face Spring, em eixos
globais ou normal e tangente, por área), os apoios, os recalques e as
forças nos nós; Add load ▸ Solid Initial Strain dá as seis componentes.
Para ligar barras e cascas aos sólidos, veja Modelos mistos.

Analysis ▸ Settings… escolhe o **solver**: Automatic (o iterativo para
modelos grandes só de elementos 3D, o direto nos demais; na estática linear,
se o iterativo não convergir, o direto assume), Direct ou Iterative, com a
tolerância e o máximo de iterações do iterativo. Durante a solução
iterativa a barra de status mostra a iteração e o resíduo, e o Cancel
interrompe na hora; o resumo no console diz o solver, os GDL, as iterações,
o resíduo e o tempo de cada etapa.

Desde a feature 038, os dois solvers usam todos os núcleos, e o iterativo usa a
**placa de vídeo** quando há uma com memória suficiente (Graphics card:
Automatic ou Off, nas mesmas opções). O processador confere a resposta em
precisão dupla e assume se a placa faltar ou falhar; o resumo diz o dispositivo,
os threads, a memória do fator e, se for o caso, por que a placa não foi usada.
O Automatic prefere o direto quando ele cabe na memória e não é caro demais, e
passa a ele se o iterativo não convergir. Os projetos passam à versão 19 do
formato; os da versão 18 abrem normalmente. Os números antes e depois estão em
`specs/features/038-performance/design.md`; medem-se com `bench_elasticity_3d`,
`bench_modal`, `bench_transient` (com `gpu` no fim, na placa) e
`bench_large_scene`.

Nos resultados, a superfície externa é pintada pela grandeza (as seis
tensões, as principais, von Mises, Tresca e as deformações), com média nos
nós ou por elemento. A linha Cut da barra de resultados liga um **plano de
corte** normal a X, Y, Z ou a um eixo do UCS corrente: o controle deslizante
ou o valor movem o plano, Flip troca o lado removido, e a seção aparece
pintada pela grandeza, acompanhando a deformada e a troca de grandeza. Um
clique num elemento mostra as tensões no centroide e os valores nos cantos;
o painel de resultados ganha a tabela de tensões dos sólidos. Os projetos
passam à versão 9 do formato, e o `.vtu` leva as tensões 3D. O
`bench_elasticity_3d` mede a análise de um cubo de `Hex8`:
`build/release/bin/bench_elasticity_3d [células por lado] [auto|direct|iterative|both]`.

### Sólidos desenhados: malha por varredura

Desde a feature 026, o `MESH` também malha os sólidos do desenho, feitos no
femapp ou importados de um STEP. Ele reconhece sozinho os que são uma extrusão
reta (também oblíqua, com furos passantes) ou uma revolução, e os divide em
hexaedros ou prismas, camada por camada. Um sólido que não é uma coisa nem
outra é enchido com tetraedros (veja abaixo); para ter hexaedros, corte-o com o
`SLICE` em partes mais simples. Um corte pode não bastar: um suporte em L com furos nas duas abas
pede dois, um em cada lado do encontro. Os sólidos que se tocam numa face
inteira partilham os nós dela, e as divisões passam de um ao outro; os que se
tocam só em parte de uma face, ou se atravessam, são recusados com o lugar.

O `MESHSOLID` e o painel de propriedades dão o tamanho, o elemento, as
camadas, a graduação e o modo de cada sólido. O `MESHSWEEP` dá a uma região
uma altura ou um ângulo: o `MESH` cria então os elementos 3D sem que o
sólido precise ser desenhado.

O material se dá ao sólido selecionado, e as cargas, molas e apoios, às
faces dele, clicadas com o desenho ou a malha à vista. Essas atribuições
ficam no sólido, não na malha: valem depois de outro `MESH`, seguem o `MOVE`,
o `COPY` e as demais transformações e, depois de um corte ou de uma
booleana, continuam nas faces que restaram, com um aviso das que se
perderam. As barras e as regiões 2D não se ligam aos sólidos. Os projetos
passam à versão 10 do formato. O `bench_sweep` mede a malha:
`build/release/bin/bench_sweep`.

### Sólidos em tetraedros

Desde a feature 037, o `MESH` enche qualquer sólido com tetraedros: os que não se
varrem, sozinho, e os que você marcar com o tipo **Tetrahedra** (`MESHSOLID` ▸ `T`,
ou o painel de propriedades). Só o tamanho se aplica a eles.

- **Vizinhos:** um sólido de tetraedros partilha os nós com o vizinho que toca numa
  face inteira. Contra hexaedros, uma camada de pirâmides faz a passagem. As
  superfícies iguais a uma face, e as barras sobre faces e arestas, também partilham
  os nós. O que só encosta aparece no relatório: use **Connect to Solids...**.
- **Paredes finas:** se a malha da pele se cruza, o programa tenta de novo com
  metade e um quarto do tamanho, e o relatório avisa. Se ainda assim não couber, o
  sólido fica de fora com o motivo: use um tamanho menor.
- **Precisão:** o `Tet4` é rígido demais em flexão. Para tensões, use a ordem
  quadrática (`MESHORDER`), que dá `Tet10`.
- Os projetos passam à versão 18 do formato. O `bench_tetra` mede a malha:
  `build/release/bin/bench_tetra [box|ball] [tamanho]`.

### Superfícies e malha de superfície

Desde a feature 027, o desenho tem **superfícies**: cascas abertas de uma ou
mais faces de qualquer forma (planas, cilíndricas, esféricas, de revolução,
B-spline), com furos. Elas vêm do `EXTRUDE` e do `REVOLVE` de curvas abertas
(ou de perfis fechados com `Mode` `Surface`), do `EDGESURF` (quatro curvas que
se encontram), do `PLANESURF`, do `EXTRACTFACES` (cópia de faces de sólidos) e
dos STEP e IGES, cujas faces soltas e cascas abertas antes eram descartadas.
São desenhadas, escolhidas, movidas e copiadas como os sólidos (Draw ▸
Surfaces).

O `MESH` malha as superfícies em triângulos (`Tri3`, o padrão) ou
quadriláteros (`Quad4`), livre ou estruturada, com o tamanho do
`MESHSURFACE` ou do painel. Cada face é malhada no espaço paramétrico dela,
mas os tamanhos e os ângulos são medidos sobre a superfície, e a malha fica
mais fina onde ela curva mais; a costura de um cilindro não aparece e um polo
é um nó só. O tipo `Surface` do `MESHSOLID` malha só a pele de um sólido. As
superfícies que se tocam por uma aresta (ou parte dela) partilham os nós; as
barras sobre uma aresta ou dentro de uma face, também; e uma superfície sobre
a face de um sólido varrido usa os nós dela. Cruzamentos e contatos parciais
viram avisos no relatório. Esses elementos ainda não entram na análise (as
cascas são da feature 035): ela os deixa de fora com um aviso. Os projetos
passam à versão 11 do formato. O `bench_surface` mede a malha:
`build/release/bin/bench_surface`.

### Placas e cascas

Desde a feature 035, as regiões e as superfícies são analisadas como placas e
cascas, em qualquer posição do espaço, com flexão, membrana e cortante.

- **Atribuir:** selecione regiões, superfícies ou sólidos malhados como
  superfície e use Model ▸ **Assign Shells…**: material, espessura, a direção do
  eixo x local (automática: X global) e a inversão da normal. Com a atribuição
  escolhida na árvore, o viewport desenha a normal e os eixos. A malha tem de ser
  de ordem linear (Tools ▸ Mesh Order).
- **Bordas:** Model ▸ **Pick Region or Surface Edges** escolhe bordas no viewport;
  apoios, recalques, molas, massas e forças nodais vão para elas e continuam
  valendo depois de um novo `MESH`. Uma edição que renumera as bordas da
  superfície as perde, com aviso.
- **Cargas** (Add load): **Face Pressure** (positiva contra a normal) e **Face
  Traction**; **Shell Edge Load**, força e momento por comprimento; a variação de
  temperatura e **Shell Thickness Temperature Gradient**. Springs ▸ **Face
  Spring** faz a base elástica de um radier.
- **Vigas e treliças** que partilham nós com a casca trabalham com ela, sem
  excentricidade, a menos que se dê um afastamento (veja Modelos mistos). Cascas e
  elementos 2D de elasticidade não entram no mesmo modelo.
- **Resultados:** Nx, Ny, Nxy, Mx, My, Mxy, Vx e Vy por comprimento, e as tensões
  no topo, no meio ou na base (o topo é o lado da normal; M positivo traciona o
  topo). A média nos nós para nas dobras e entre atribuições.
- **A malha:** prefira quadriláteros. Triângulos em malha grossa são rígidos
  demais em cascas de dupla curvatura (cúpulas), e as frequências mais altas pedem
  malha fina.

Valem as análises estática, modal e transiente; segunda ordem e flambagem de
cascas, não. O `bench_shell` mede uma cobertura de 100 mil graus de liberdade.

### Modelos mistos: barras, cascas e sólidos

Desde a feature 036, barras, cascas e elementos 3D trabalham no mesmo modelo, nas
análises estática linear, modal e transiente, sem precisar casar as malhas.

- **Ligar:** Model ▸ **Connect to Solids...** com pontos, linhas, regiões,
  superfícies ou bordas selecionados; sem seleção, liga todas as barras e cascas.
  Os nós que tocam um sólido passam a segui-lo. **Rigid** passa forças e momentos;
  **Hinge**, só forças. O alcance (**Reach**) aceita uma folga; 0 é o automático.
- **Sem ligação,** uma viga ou casca que divide nós com um sólido gira livre ali,
  e o programa avisa.
- **Viga abaixo ou acima da casca:** no comando **Offsets...** das barras, **Along
  the shell normal** move a viga pela normal da casca.
- **Pilar sobre casca:** os dois dividem um só nó, e o programa não conhece ali a
  largura do pilar. A força axial muda pouco com a malha, mas os giros por momento
  e, sobretudo, por torção em torno da normal crescem quando ela é refinada.
- **Tensões:** as das cascas estão nos eixos locais delas; as dos sólidos, nos
  globais. Não compare componente a componente na junção.
- **Solver:** o Automatic usa sempre o direto quando há vigas ou cascas. O
  `bench_mixed` mede um modelo de 97 mil graus de liberdade (cerca de 95 s).

### Elementos quadráticos

Desde a feature 028, a análise aceita os elementos quadráticos: `Tri6`,
`Quad8` e `Quad9` nos três estados planos, e `Tet10`, `Hex20`, `Hex27`,
`Wedge15`, `Wedge18` e `Pyramid13` em 3D, importados de um `.msh` ou criados
pelo `MESH` com a ordem **Quadrática** (`MESHORDER`, ou Tools ▸ Mesh Order):
cada aresta da malha ganha um nó no meio, partilhado pelos itens vizinhos.
Desde a feature 029, esse nó fica sobre a geometria: no meio do arco das
bordas curvas das regiões (arcos, círculos, elipses, splines), sobre as
superfícies e peles e sobre as faces curvas e os arcos de revolução dos
sólidos varridos, com os nós internos acompanhando a curvatura. Um elemento
que a curvatura inverteria é corrigido ou volta à corda, e o relatório do
`MESH` diz quantos nós ficaram sobre a geometria e quais itens tiveram
arestas mantidas retas. A família **Lagrange** (`MESHORDER` ▸ `F`amily, ou
Tools ▸ Mesh Order) dá `Quad9`, `Hex27`, `Wedge18` e `Pyramid14`, com nós no
centro das faces e dos elementos; a **Serendipity** é o padrão. O viewport
subdivide cada face conforme a curvatura, dentro de um orçamento de
triângulos.

A integração é completa por padrão; a reduzida (painel de propriedades das
atribuições) vale para os quadriláteros, hexaedros e prismas quadráticos e
tira o travamento de peças esbeltas, mas pode deixar modos espúrios: uma
análise singular com ela sugere a completa. As tensões são dadas em todos os
nós do elemento, a média nos nós inclui os de meio de aresta, e o viewport
desenha as faces subdivididas, de modo que as cores, a deformada e o corte
seguem o campo quadrático. Os testes conferem as taxas de convergência e os
benchmarks de Cook, NAFEMS LE1 e LE10, Lamé e da viga em balanço. Os
projetos passam à versão 12 do formato (13 com a família, na 029).

### A análise (menu Analysis)

Com o modelo pronto, o menu **Analysis** roda a análise (feature 011):

- **Settings…** escolhe o tipo, para todos os casos: linear, segunda
  ordem (com a tolerância e o máximo de iterações), flambagem linear
  (com o número de modos), **modal** (feature 033: o número de frequências e
  a massa consistente ou concentrada) ou **transiente** (feature 034, abaixo).
- **Run analysis** (F5) analisa o caso ou a combinação ativa. **Run all**
  analisa todos, em ordem.
- **Durante a análise:** a barra de status mostra a etapa e o progresso, e
  a interface continua respondendo. **Cancel**, o botão da barra ou o Esc
  interrompem a análise. As edições feitas enquanto ela roda não a
  atingem.
- **O resultado de cada caso:**
  - o console recebe um resumo com os maiores deslocamentos e esforços, o
    equilíbrio das reações e, na flambagem, os fatores;
  - um caso com erros na conferência não roda: o dock Check abre com os
    problemas;
  - uma falha da análise, como um mecanismo, aparece no console e na
    conferência, com os nós e elementos citados realçados.
- **O dock Results** (Show Results) mostra as tabelas do caso escolhido:
  deslocamentos, reações, esforços nas barras ou modos de flambagem. Na
  análise modal, a tabela dos modos traz a frequência, o período, ω e a massa
  efetiva em x, y e z, com o acumulado; a linha escolhida é o modo desenhado.
  Selecionar linhas realça os nós e as barras no viewport.
- **Atual ou desatualizado:** a árvore mostra, ao lado de cada caso, o
  tipo do resultado e se ele ainda vale ("linear · current"). Qualquer
  edição o deixa "out of date"; desfazer até o estado analisado volta a
  "current".

A análise modal vale para qualquer modelo (barras, sólidos 2D e 3D). Precisa da
massa específica dos materiais. As cargas não mudam as frequências: não é
preciso ter um caso de carga, e **Run all** calcula uma vez só. Um modelo sem
apoios é aceito, com os movimentos de corpo rígido a 0 Hz. Model ▸ **Nodal
Mass…** põe massas pontuais (equipamentos) em pontos; elas também pesam quando
há peso próprio.

#### A análise transiente

A resposta no tempo (feature 034), por integração direta (Newmark) ou por
superposição dos primeiros modos. Também precisa da massa específica.

- **A função do tempo** de cada caso (**Function of Time…** nas propriedades do
  caso ou no menu dele na árvore) diz como as suas cargas variam: constante,
  degrau, rampa, pulsos, harmônica ou uma tabela colada de uma planilha. Numa
  combinação, cada caso segue a sua.
- **Settings…** tem a duração, o passo, de quantos em quantos passos guardar um
  instante, o início (em repouso, ou em equilíbrio com as cargas constantes), o
  amortecimento (Rayleigh por α e β ou por duas razões; ou uma razão igual em
  todos os modos) e a aceleração da base. Com a base em movimento, tudo é
  relativo a ela.
- **O passo:** use no máximo 1/10 do menor período que importa.
- **Os instantes:** cada um guarda o resultado completo. Se fossem ocupar mais
  de 4 GB, a análise não começa e diz de quantos em quantos passos guardar.
- **No dock Results**, o controle dos instantes escolhe e toca a resposta; a
  escala e as cores são as mesmas em todos. **Show Time History** abre o gráfico
  de um nó no tempo, com exportação em CSV.
- **No ParaView**, a exportação `.vtu` grava um arquivo por instante, com o tempo.

O `bench_transient` mede a análise e o `bench_instants`, a troca de instantes.

### Os resultados no viewport

Depois de uma análise, o resultado escolhido no dock Results pode ser
desenhado no lugar da malha (feature 012). Para isso, marque **Show in
viewport** no alto do dock ou use View ▸ **Show Results in Viewport**.

- **Deformada:** cada barra é desenhada curva, como o núcleo a calcula. A
  escala é automática (o maior deslocamento vale 10% do tamanho da
  estrutura), mas pode ser a do usuário (**User**) ou a real (**Real**). A
  forma original pode aparecer por baixo (**Original**).
- **Cores:** a grandeza escolhida colore as barras: deslocamentos (u, v,
  w, |u|), rotações ou esforços (N, Vy, Vz, T, My, Mz), com legenda e
  unidades. As cores podem ser contínuas ou em faixas (**Bands**), e a
  faixa pode ser fixada (**Fixed range**). **None** desliga as cores.
- **Flambagem e modal:** o modo e o seu fator, ou a sua frequência, aparecem no
  alto do viewport. **Play**
  anima o modo, ou a deformada de um caso estático.
- **Valores:** as reações aparecem como setas com os valores, e o máximo e
  o mínimo da grandeza ficam marcados. Um clique numa barra ou num nó
  mostra o valor ali.
- **Desatualizado:** se o modelo mudar depois da análise, um aviso em
  laranja aparece no alto do viewport.

O `bench_result_view` mede a preparação de um resultado com o pórtico de
cerca de 10⁵ barras: `build/release/bin/bench_result_view`.

### Diagramas e seções extrudadas

Num resultado estático ou de segunda ordem, a barra de opções do dock
Results também desenha o diagrama de um esforço (feature 013):

- **Diagram:** N, Vy, Vz, T, My ou Mz, ou **None**. O diagrama fica no
  plano local de cada barra, sobre a forma original, com os momentos do
  lado tracionado. Os valores positivos e os negativos têm cores
  diferentes. Ele pode aparecer junto com as cores da 012. Num modo de
  flambagem, não há diagrama.
- **Scale:** automática (o maior valor vale 8% do tamanho da estrutura)
  ou a do usuário (**User**).
- **Values:** os valores nas pontas de cada barra e o extremo dentro dela,
  com a posição x. Os rótulos de barras muito pequenas na tela, ou que
  cobririam outros, não aparecem.

View ▸ **Show Sections** desenha as barras com a seção extrudada: no
modelo, com a cor neutra, ou no resultado, deformadas e coloridas. Uma
barra sem forma de seção aparece com um quadrado de mesma área. Com barras
demais, os contornos são simplificados ou as barras viram linhas, com um
aviso na barra de status.

O `bench_diagrams` mede o diagrama de Mz no mesmo pórtico e a seção
extrudada de cerca de 10⁴ barras: `build/release/bin/bench_diagrams`.

### Arquivos de projeto (menu File)

O projeto guarda o desenho, o modelo, as malhas, os resultados e a vista
(câmera e opções de exibição) num arquivo só (feature 014):

- **New** (Ctrl+N), **Open** (Ctrl+O), **Save** (Ctrl+S) e **Save As**
  (Ctrl+Shift+S). Com alterações não salvas, New, Open e fechar a janela
  perguntam se é para salvar. O título mostra o nome e um `*` quando há
  alterações.
- **Dois formatos.** O binário (`.femapp`) é o padrão: compacto, com
  conferência de integridade (CRC32). O de texto (`.femapp.json`) é JSON
  legível, cerca de 2,5 vezes maior e mais lento. O Save As escolhe o
  formato pelo filtro; o Save mantém o do arquivo aberto. Ao abrir, o
  formato é reconhecido pelo conteúdo.
- **Recent Files** lista os 10 últimos projetos.
- **Autosave.** Com alterações, uma cópia de recuperação é gravada a cada 5
  minutos (Off, 2, 5, 10 ou 30 em File ▸ Autosave), na pasta de dados do
  aplicativo, sem tocar no seu arquivo. Se o femapp não fechar
  normalmente, ele oferece recuperar a cópia na próxima vez.
- **Export VTU** grava a malha e os resultados para o
  [ParaView](https://www.paraview.org): um `.vtu` por resultado (na
  flambagem, um por modo) e um `.pvd` que os reúne, ou um `.vtu` só com a
  malha quando não há resultado.

Abrir e salvar rodam fora da interface, com o progresso na barra de status.
O `bench_project_file` mede os dois formatos com o desenho de 10⁵ trechos e
a malha de 10⁶ Tet4 e com o pórtico de cerca de 10⁵ barras, e grava o
projeto grande em `nfr_005_02.femapp`:
`build/release/bin/bench_project_file [arquivo.femapp]`.

Para malhas grandes (centenas de milhares de elementos ou mais), use o build
de Release (`cmake --preset release` e `cmake --build --preset release`): o
build `dev` é de depuração e chega a ser dez vezes mais lento. O
`bench_mesh_scene` mede a importação e a seleção de um arquivo:
`build/release/bin/bench_mesh_scene <arquivo.msh>`.

### Arquivos de CAD (File ▸ Import CAD e Export CAD)

O femapp troca geometria com outros programas de CAD (feature 020):

- **Import CAD...** (ou `IMPORT` na linha de comando, ou soltar o arquivo
  na janela) lê **STEP** (AP203, AP214, AP242) e **IGES**. O formato é reconhecido pelo conteúdo. Os
  sólidos entram como sólidos (reparados quando preciso; faces soltas que
  fecham são costuradas), as faces e cascas abertas como superfícies
  (feature 027), as curvas como curvas, com as camadas, as cores
  e os nomes. A importação é um passo só do desfazer, e os objetos novos
  ficam selecionados. Um relatório diz o que entrou, o que foi reparado e
  o que ficou de fora, e a unidade do
  arquivo é convertida para a do projeto.
- **Export CAD...** (ou `EXPORT`) grava o desenho, ou só a seleção, em
  **STEP** AP214. As cotas ficam de fora (contadas).
- DXF e DWG não são lidos: salve-os como STEP ou IGES no programa de
  origem.

O `bench_cad_io` mede a leitura e a escrita de um STEP grande:
`build/release/bin/bench_cad_io [peças]`.

## Presets

| Preset | Uso |
|--------|-----|
| `dev` | Desenvolvimento: Debug, compilador padrão da plataforma |
| `release` | Release, compilador padrão da plataforma |
| `windows-msvc`, `macos-clang`, `linux-gcc`, `linux-clang` | Usados no CI: RelWithDebInfo com avisos tratados como erro |

Opções do CMake: `FEMAPP_BUILD_TESTS` (padrão `ON`) e
`FEMAPP_WARNINGS_AS_ERRORS` (padrão `OFF`).

## Formatação e análise estática

O CI usa `clang-format` e `clang-tidy` na **versão 19**; use a mesma versão
localmente para evitar diferenças. No Windows eles vêm com o Visual Studio, em
`VC\Tools\Llvm\x64\bin`.

```bash
clang-format -i $(git ls-files 'src/*.cpp' 'src/*.hpp' 'tests/*.cpp')
```

## Estrutura

| Pasta | Conteúdo |
|-------|----------|
| `src/core` | Núcleo numérico (sem Qt) |
| `src/geom` | Geometria, sobre o OpenCASCADE (sem Qt) |
| `src/mesher` | Geração de malha (sem Qt) |
| `src/io` | Leitura e escrita de arquivos |
| `src/render` | Renderização por GPU (Qt RHI) |
| `src/app` | Interface gráfica e executável |
| `tests` | Testes (Catch2) |
| `specs` | Especificações: constituição, produto, arquitetura, roadmap e features |

## Como o projeto é desenvolvido

O femapp segue desenvolvimento guiado por especificação. Leia
[specs/constitution.md](specs/constitution.md) e [CLAUDE.md](CLAUDE.md) antes de
contribuir.

## Licença

[MIT](LICENSE). Qt (LGPLv3) e OpenCASCADE (LGPL 2.1 com exceção) são ligados
dinamicamente.
