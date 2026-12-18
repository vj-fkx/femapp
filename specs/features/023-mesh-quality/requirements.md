# Requisitos — 023 mesh-quality

Status: aprovado · Data: 2026-12-18

## 1. Contexto e objetivo

A 021 e a 022 geram malhas de regiões, e a 003 lê malhas `.msh` de fora,
2D e 3D. Hoje o engenheiro só sabe da qualidade pelo "menor ângulo" de cada
região livre no relatório: não vê onde estão os elementos ruins nem tem
números comparáveis entre tipos de elemento. Um elemento distorcido estraga
a análise da 024 em diante sem aviso.

Esta feature dá as **métricas de qualidade** de todo elemento de área e de
volume (razão de aspecto, jacobiano escalado, ângulo mínimo e máximo), o
**modo de cor por qualidade** com legenda, o **destaque dos elementos
abaixo de um limite configurável**, um **painel de qualidade** com o
histograma e as estatísticas, e o **`MeshRunner`**: o MESH com o progresso
em porcentagem na barra de status e um botão de cancelar. Atende o
REQ-G-09.

A suavização por otimização (Winslow, por ângulo), adiada da 022, fica de
fora (decisão do mantenedor, 2026-12-18).

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero números de qualidade de cada elemento,
  com o mesmo significado em triângulos, quadriláteros, tetraedros e
  hexaedros, para julgar a malha antes de analisar.
- **US-2** Como engenheiro, quero ver a malha colorida pela qualidade e os
  elementos ruins destacados, para achar onde corrigir o desenho ou o
  tamanho.
- **US-3** Como engenheiro, quero um painel com o histograma e o pior
  elemento, e ir até ele com um clique.
- **US-4** Como engenheiro, quero ver o progresso de um MESH demorado e
  poder cancelá-lo.

## 3. Requisitos funcionais (EARS)

### Métricas

| ID | Requisito | História |
|----|-----------|----------|
| REQ-023-01 | O sistema DEVE calcular, para todo elemento de área (famílias triângulo e quadrilátero) e de volume (tetraedro, hexaedro, prisma e pirâmide) da malha atual, gerada ou importada, de qualquer ordem que a `core::Mesh` aceita, quatro métricas: **razão de aspecto**, **jacobiano escalado**, **ângulo mínimo** e **ângulo máximo**. Elementos de ponto e de linha não têm qualidade e ficam fora das estatísticas. | US-1 |
| REQ-023-02 | O **jacobiano escalado** DEVE ser o menor, entre os pontos avaliados, do determinante do jacobiano dividido pelo produto dos comprimentos das arestas que saem do canto (em 2D, das duas; em 3D, das três), normalizado para valer 1 no elemento ideal (triângulo equilátero, quadrado, tetraedro regular, cubo, prisma e pirâmide regulares) e ≤ 0 num elemento invertido ou degenerado. Nos lineares, os pontos são os cantos. Nos tipos com funções de forma da 006 de ordem 2 (`Tri6`, `Quad8`, `Quad9`, `Tet10`, `Hex20`, `Hex27`, `Wedge15`, `Wedge18`), são todos os nós, com essas funções, para pegar a distorção das arestas curvas. Nos demais de ordem alta, só os cantos, como se fossem lineares. | US-1 |
| REQ-023-03 | A **razão de aspecto** DEVE valer 1 no elemento ideal e crescer com a distorção: no triângulo e no tetraedro, a razão entre o raio circunscrito e o inscrito, dividida pela do elemento regular (2 no triângulo, 3 no tetraedro); nos demais, a razão entre a maior e a menor aresta ponderada pelas direções principais do elemento, como na definição usual (Verdict). Um elemento degenerado DEVE dar razão infinita. Os quadráticos são medidos pelos cantos. | US-1 |
| REQ-023-04 | Os **ângulos** DEVEM ser, nos elementos de área, os ângulos internos nos cantos; nos de volume, os ângulos diedros entre faces vizinhas. O mínimo e o máximo DEVEM vir em graus. Os quadráticos são medidos pelos cantos. | US-1 |
| REQ-023-05 | O cálculo DEVE ficar em `mesher`, sem Qt, sobre uma `core::Mesh` qualquer, aceitar o cancelamento e usar várias threads com resultado igual ao de uma. | US-1 |
| REQ-023-06 | O "menor ângulo" que o relatório do MESH dá por região livre (022) DEVE vir das mesmas métricas. | US-1 |

### Limites e destaque

| ID | Requisito | História |
|----|-----------|----------|
| REQ-023-07 | Cada métrica DEVE ter um limite configurável: um elemento é **ruim** numa métrica quando passa do limite dela (jacobiano escalado abaixo de 0,3; razão de aspecto acima de 5; ângulo mínimo abaixo de 20°; ângulo máximo acima de 150°, como padrões). Os ângulos de volume (diedros) DEVEM ter limites próprios (10° e 165° como padrões). Um elemento invertido (jacobiano escalado ≤ 0) DEVE ser sempre ruim. | US-2 |
| REQ-023-08 | Os limites DEVEM ser guardados nas configurações do programa (não no projeto) e valer para todo projeto aberto. | US-2 |
| REQ-023-09 | ENQUANTO o destaque dos elementos ruins estiver ligado (View ▸ Mesh Quality ▸ Highlight Poor Elements), O sistema DEVE desenhar os elementos ruins na métrica escolhida numa cor de destaque, por cima de qualquer modo de cor, e os invertidos sempre, numa segunda cor. | US-2 |

### Modo de cor e legenda

| ID | Requisito | História |
|----|-----------|----------|
| REQ-023-10 | O sistema DEVE oferecer o modo de cor **By Quality** junto de By Dimension e By Group, com a escolha da métrica (submenu View ▸ Mesh Quality ▸ Metric). Cada elemento de área ou de volume DEVE ser pintado pelo valor da métrica no mapa de cores da 012, do pior ao melhor; os de ponto e de linha, em cinza neutro. | US-2 |
| REQ-023-11 | ENQUANTO o modo By Quality estiver ativo, O sistema DEVE mostrar a legenda com o nome da métrica, a faixa de valores e a marca do limite, como a legenda dos resultados da 012. | US-2 |
| REQ-023-12 | QUANDO a malha mudar (MESH, importação, abrir projeto, desfazer de uma importação), O sistema DEVE recalcular a qualidade e atualizar o modo de cor, o destaque e o painel. A qualidade não DEVE entrar no arquivo de projeto: ela é recalculada ao abrir. | US-2 |

### Painel de qualidade

| ID | Requisito | História |
|----|-----------|----------|
| REQ-023-13 | O sistema DEVE ter um painel **Mesh Quality** (dock, aberto em View ▸ Mesh Quality ▸ Panel) com: a escolha da métrica, o limite dela (editável), o histograma da métrica sobre os elementos de área e de volume com as barras além do limite na cor de destaque, e o mínimo, a média, o máximo, o número de elementos ruins e de invertidos. | US-3 |
| REQ-023-14 | O painel DEVE ter os botões **Select Poor** (seleciona os elementos ruins na métrica, na seleção de elementos da 004) e **Zoom to Worst** (seleciona o pior elemento e enquadra a vista nele). Clicar numa barra do histograma DEVE selecionar os elementos daquela faixa. | US-3 |
| REQ-023-15 | QUANDO um só elemento estiver selecionado, O sistema DEVE mostrar as quatro métricas dele no painel de propriedades, só para leitura, com a marca das que estão além do limite. | US-3 |
| REQ-023-16 | SE não houver malha, ou a malha não tiver elementos de área nem de volume, ENTÃO o painel DEVE dizer isso e desligar os botões; o modo By Quality pinta tudo de cinza. | US-3 |

### Relatório

| ID | Requisito | História |
|----|-----------|----------|
| REQ-023-17 | Ao fim do MESH e da importação de um `.msh`, o relatório no console DEVE trazer, por métrica, o pior valor e o número de elementos ruins, e o número de invertidos. Com invertidos, DEVE vir um aviso com o número do primeiro. | US-1, US-2 |

### MeshRunner

| ID | Requisito | História |
|----|-----------|----------|
| REQ-023-18 | O MESH DEVE rodar no `MeshRunner` (o `LineMeshJob` generalizado), numa thread fora da interface, com a qualidade calculada na mesma execução, depois da malha. | US-4 |
| REQ-023-19 | ENQUANTO o MESH estiver rodando, O sistema DEVE mostrar na barra de status a etapa (barras, região k de n, qualidade, cena) e a porcentagem, que só cresce, e um botão **Cancel**. A tecla Esc no console DEVE ter o mesmo efeito. | US-4 |
| REQ-023-20 | QUANDO o usuário cancelar o MESH, O sistema DEVE parar em até 0,5 s, escrever no console que foi cancelado e manter a malha anterior inalterada (REQ-G-10). | US-4 |

### Textos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-023-21 | Os textos novos (menus, painel, legenda, relatório, barra de status) DEVEM passar por `tr()` e ter a tradução pt_BR. | US-1 a US-4 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-023-01 | As quatro métricas de 1 milhão de `Quad4` em até 0,5 s e de 1 milhão de `Tet4` em até 1 s, em Release na máquina de referência. | Benchmark `bench_quality` |
| NFR-023-02 | Trocar a métrica, o limite ou o modo de cor numa malha de 1 milhão de elementos em até 0,2 s, mantendo os 30 FPS da 004. | Benchmark da cena + roteiro manual |
| NFR-023-03 | A memória da qualidade até 16 bytes por elemento. | Teste |
| NFR-023-04 | O progresso do MESH é atualizado pelo menos 4 vezes por segundo numa malha que leva mais de 1 s. | Teste do `app` |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-023-01 a 04) Testes de `mesher`: os elementos ideais de
  cada tipo dão jacobiano escalado 1, razão de aspecto 1 e os ângulos
  ideais; casos à mão (triângulo 30-60-90, losango, trapézio, tetraedro
  achatado, hexaedro torcido, `Quad8` com aresta curva) dão os valores
  esperados; invertidos e degenerados dão jacobiano ≤ 0 e razão infinita;
  as métricas não mudam com translação, rotação e escala.
- [x] **AC-2** (REQ-023-05, 06) Testes: 1 e várias threads iguais; o
  cancelamento; o menor ângulo do relatório da 022 igual ao da métrica.
- [x] **AC-3** (REQ-023-07, 08, 09, 10, 11, 12) Testes do `render` e do
  `app`: as cores por qualidade, o cinza das barras, o destaque com os
  limites, os invertidos, a legenda com o limite, a atualização depois de
  um MESH e de abrir um projeto, os limites guardados nas configurações.
- [x] **AC-4** (REQ-023-13 a 16) Testes do `app`: o histograma (contagens
  por faixa), as estatísticas, Select Poor, Zoom to Worst, o clique numa
  barra, as métricas no painel de propriedades, o painel sem malha.
- [x] **AC-5** (REQ-023-17) Testes: o relatório do MESH e da importação,
  com e sem invertidos.
- [x] **AC-6** (REQ-023-18, 19, 20, NFR-023-04) Testes do `app`: o
  progresso que só cresce, as etapas, o cancelamento pelo botão e pelo Esc
  mantendo a malha anterior.
- [x] **AC-7** (REQ-023-21) Teste das traduções dos textos novos.
- [x] **AC-8** (NFR-023-01, 03) Benchmark dentro do limite, com o número em
  `tasks.md`.
- [ ] **AC-9** (REQ-023-09 a 15, NFR-023-02) Roteiro manual: uma chapa com
  furos malhada em `Quad4` e um `.msh` 3D de tetraedros importado; o modo
  By Quality com cada métrica, o destaque, o painel, Zoom to Worst; um MESH
  de 1 milhão de elementos cancelado no meio; os 30 FPS.

## 6. Fora de escopo

- Suavização por otimização (Winslow, por ângulo) e melhoria automática dos
  elementos ruins (adiada pelo mantenedor; feature futura).
- Refinamento guiado pela qualidade ou pelo erro da análise.
- Qualidade da malha deformada dos resultados e das malhas de seção (007).
- Outras métricas (skew, warping, taper, distorção de Jacobiano por ponto
  de Gauss); a biblioteca Verdict como dependência (as definições seguem
  as dela, implementadas no `mesher`).
- Guardar a qualidade ou os limites no arquivo de projeto.
- Progresso e cancelamento da importação de `.msh` além do que a 004 já tem.

## 7. Requisitos globais relacionados

REQ-G-05, REQ-G-06, REQ-G-09, REQ-G-10, REQ-G-20, REQ-G-23.

## 8. Questões em aberto

Nenhuma. Decididas pelo mantenedor em 2026-12-18: métricas de todos os
tipos de área e de volume, lineares e quadráticos, gerados e importados;
modo de cor, destaque, relatório e um painel com histograma; suavização
adiada; `MeshRunner` com o progresso e o cancelamento na interface.
