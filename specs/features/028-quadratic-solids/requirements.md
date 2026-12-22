# Requisitos — 028 quadratic-solids

Status: aprovado · Data: 2026-12-22

## 1. Contexto e objetivo

Os elementos de elasticidade da 024 (`Tri3`, `Quad4`) e da 025 (`Tet4`,
`Wedge6`, `Pyramid5`, `Hex8`) são lineares: travam em flexão, pedem malhas
finas para concentrações de tensão e, no `Tet4`, dão tensões constantes por
elemento. As funções de forma quadráticas já estão no `core` (exceto a da
`Pyramid13`), mas a verificação recusa os elementos quadráticos ("vêm com a
feature 028"). Esta feature dá à análise os elementos quadráticos 2D e 3D,
com convergência comprovada por benchmarks, e uma primeira forma de criá-los
no femapp: a elevação da malha com nós de meio de aresta retos. A colocação
desses nós sobre a geometria curva fica para a 029.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero analisar malhas quadráticas importadas
  (`Tri6`, `Quad8`, `Tet10`, `Hex20`...), para ter tensões precisas com
  poucos elementos.
- **US-2** Como engenheiro, quero que o `MESH` do femapp gere elementos
  quadráticos, para não depender de um gerador externo.
- **US-3** Como engenheiro, quero escolher a integração completa ou reduzida
  dos quadriláteros e hexaedros quadráticos, para fugir do travamento em
  peças esbeltas.
- **US-4** Como engenheiro, quero ver os resultados com a variação
  quadrática dentro dos elementos (cores, deformada, corte), para não ler
  um campo de cantos onde o elemento dá mais.
- **US-5** Como mantenedor, quero benchmarks de convergência e da NAFEMS,
  para confiar nos elementos novos.

## 3. Requisitos funcionais (EARS)

### Elementos (core)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-028-01 | O `core` DEVE ter elementos de elasticidade linear isotrópica 2D sobre `Tri6`, `Quad8` e `Quad9`, nos três estados da 024 (plano de tensão com a espessura, plano de deformação, axissimétrico), com dois GDL por nó. | US-1 |
| REQ-028-02 | O `core` DEVE ter elementos de elasticidade linear isotrópica 3D sobre `Tet10`, `Hex20`, `Hex27`, `Wedge15`, `Wedge18` e `Pyramid13`, com três GDL por nó. A `Pyramid13` DEVE ter funções de forma próprias (racionais, compatíveis nas faces com o `Tet10` e o `Hex20`), que o `core` ainda não tem. | US-1 |
| REQ-028-03 | Cada elemento DEVE ter a integração **completa** (a matriz de rigidez exata para o elemento sem distorção) como padrão. `Quad8`, `Quad9`, `Hex20`, `Hex27`, `Wedge15` e `Wedge18` DEVEM ter também a integração **reduzida** (uma ordem abaixo: 2×2 nos quadriláteros, 2×2×2 nos hexaedros, a correspondente nos prismas), escolhida por atribuição. | US-3 |
| REQ-028-04 | Os elementos DEVEM passar o patch test de deformação constante (todas as formas, as duas integrações, malhas distorcidas e malhas que misturam formas da mesma ordem), dentro de 1e-10 relativo: com a integração completa também com os nós de meio de aresta fora do meio (arestas curvas); com a reduzida, em malhas distorcidas de arestas retas (uma regra reduzida não integra exatamente um elemento curvo; decidido em 2026-12-22). | US-5 |
| REQ-028-05 | As cargas de corpo (peso próprio), a variação de temperatura e a deformação inicial da 024 e da 025 DEVEM valer para os elementos quadráticos, integradas com a mesma ordem da rigidez completa. | US-1 |
| REQ-028-06 | As cargas, molas e apoios distribuídos em bordas (2D) e faces (3D) DEVEM dar as forças nodais consistentes com as funções de forma quadráticas da borda (`Line3`) ou da face (`Tri6`, `Quad8`, `Quad9`), com a resultante igual à integral exata. Os apoios e recalques de uma borda ou face DEVEM valer também para os nós de meio de aresta dela. | US-1 |
| REQ-028-07 | QUANDO um elemento quadrático tiver jacobiano não positivo num ponto de integração ou num nó (um nó de meio de aresta longe demais do meio), a verificação DEVE recusar a análise nomeando o elemento. | US-1 |
| REQ-028-08 | SE uma análise com integração reduzida falhar por rigidez singular (modos espúrios), ENTÃO a mensagem DEVE nomear a integração reduzida como causa provável e sugerir a completa. | US-3 |

### Modelo e verificação (setup)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-028-09 | A verificação NÃO DEVE mais recusar os tipos de REQ-028-01 e 02. Os demais tipos de ordem maior que 1 (`Tri10`, `Hex64`...) DEVEM seguir recusados, com a mensagem atualizada. | US-1 |
| REQ-028-10 | As atribuições 2D (024) e 3D (025) DEVEM ganhar a escolha da integração (Completa / Reduzida), que vale só para os tipos que a têm; o `Hex8` mantém a formulação da 025. O painel de propriedades e a árvore do modelo DEVEM mostrar e editar a escolha. | US-3 |
| REQ-028-11 | QUANDO elementos lineares e quadráticos partilharem uma aresta ou face sem partilhar o nó de meio de aresta, a verificação DEVE avisar (malha não conforme), com a contagem e um elemento de exemplo; a análise segue. | US-1 |
| REQ-028-12 | Barras (`Truss`, `Beam`) PODEM partilhar os nós de canto dos elementos quadráticos, como nos lineares; SE uma barra usar um nó de meio de aresta, a análise DEVE seguir normalmente (o nó é um nó como outro). | US-1 |

### Elevação da malha (mesher e app)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-028-13 | O desenho DEVE ter um ajuste **ordem dos elementos** (Linear, o padrão, ou Quadrática), dado por um comando (`MESHORDER`) e por um item do menu Tools, salvo no projeto e desfeito pelo desfazer. | US-2 |
| REQ-028-14 | ENQUANTO a ordem for Quadrática, o `MESH` DEVE gerar os elementos de regiões, sólidos varridos e superfícies como `Tri6`, `Quad8`, `Tet10`, `Hex20`, `Wedge15` e `Pyramid13`, com os nós de meio de aresta no meio do segmento reto entre os cantos. As barras seguem `Line2`. | US-2 |
| REQ-028-15 | Os nós de meio de aresta DEVEM ser partilhados por todos os elementos que têm a aresta: entre regiões vizinhas, entre sólidos que se tocam (026), entre superfícies ligadas e entre uma superfície e um sólido varrido (027). | US-2 |
| REQ-028-16 | Os mapas da malha (bordas de regiões, faces de sólidos e de superfícies) DEVEM incluir os nós de meio de aresta, de modo que as atribuições por borda e face (REQ-028-06) os alcancem. | US-2 |
| REQ-028-17 | A qualidade da 023 DEVE ser medida também nos elementos quadráticos (o jacobiano escalado nos nós), e o relatório do `MESH` DEVE dizer a ordem dos elementos. | US-2 |

### Resultados (core, render, app)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-028-18 | O resultado DEVE trazer, por elemento quadrático, as tensões e deformações nos pontos de integração e em **todos os nós** do elemento (cantos e meios de aresta), extrapoladas dos pontos de integração, e no centroide; as grandezas da 024 e da 025 (principais, von Mises, Tresca) DEVEM valer para eles. | US-4 |
| REQ-028-19 | A média nos nós (024) DEVE incluir os nós de meio de aresta. | US-4 |
| REQ-028-20 | O viewport DEVE desenhar as faces e bordas dos elementos quadráticos **subdivididas**, de modo que a cor siga o campo quadrático, a deformada siga os deslocamentos dos nós de meio de aresta e os nós de meio de aresta fora do segmento (malha importada) apareçam curvos. O mesmo DEVE valer na seção do plano de corte da 025. | US-4 |
| REQ-028-21 | O clique num elemento quadrático DEVE mostrar as tensões no centroide e em todos os nós dele; as tabelas de tensões DEVEM listar todos os nós. | US-4 |
| REQ-028-22 | A exportação `.vtu` DEVE gravar os elementos quadráticos com os tipos de célula quadráticos do VTK, com os valores em todos os nós. | US-4 |
| REQ-028-23 | ENQUANTO houver elementos quadráticos, o desenho DEVE manter os 30 FPS de REQ-G-20 em malhas de até 1 milhão de nós (a subdivisão limitada para isso, definida no design). | US-4 |

### Projeto e textos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-028-24 | O projeto DEVE salvar a ordem dos elementos, a integração das atribuições e os resultados dos elementos quadráticos (nova versão do formato, com migração da anterior). | US-2 |
| REQ-028-25 | Os textos novos DEVEM estar em inglês no código e traduzidos para pt_BR. | — |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-028-01 | Convergência: numa solução suave conhecida, o erro dos deslocamentos (norma L2) DEVE cair com taxa ≥ 2,8 e o da energia com taxa ≥ 1,8 ao refinar a malha, para cada forma quadrática (as lineares dão ~2 e ~1). | Teste de `core` com malhas 2, 4, 8 e 16 |
| NFR-028-02 | Benchmarks: a membrana de Cook com `Quad8` (deslocamento vertical do canto 25,1 dentro de 1% na malha 8×8, a referência medida na 024 para E = 1, ν = 1/3, plano de tensão e carga total 1; o 23,96 citado antes não é alcançável com esses dados); a NAFEMS LE1 (membrana elíptica, σyy em D = 92,7 MPa dentro de 2% com `Quad8` e `Tri6`); a NAFEMS LE10 (placa espessa, σyy em D = −5,38 MPa dentro de 3% com `Hex20` e `Tet10`); o cilindro espesso de Lamé axissimétrico (`Quad8`) e 3D (`Tet10`) dentro de 1% nas tensões; a viga em balanço com uma camada de `Hex20` e de `Quad8` com integração reduzida dentro de 1% da teoria de vigas. | Testes de `core` e `setup` |
| NFR-028-03 | A montagem DEVE usar todos os núcleos (REQ-G-22); o tempo de montagem por GDL do `Hex20` DEVE ser no máximo 6 vezes o do `Hex8`, e o do `Tet10`, no máximo 4 vezes. | `bench_elasticity_3d` com os números em `tasks.md` |
| NFR-028-04 | A elevação DEVE somar ao tempo do `MESH` linear da mesma geometria no máximo 20% ou 0,3 s por milhão de elementos, o que for maior (decidido em 2026-12-22: a varredura linear é tão rápida que 20% dela não cabe a criação dos nós). | `bench_sweep` e `bench_surface` em Release |
| NFR-028-05 | Build e testes verdes nas três plataformas; a cobertura de linhas de `core` e `mesher` segue em pelo menos 80%. | CI |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-028-01 a 08, NFR-028-01) Testes de `core`: patch tests de
  todas as formas e integrações; taxas de convergência; forças nodais
  consistentes de bordas e faces quadráticas; jacobiano não positivo; a
  `Pyramid13` (partição da unidade, delta de Kronecker, compatibilidade com
  o `Tet10` e o `Hex20` nas faces).
- [x] **AC-2** (NFR-028-02) Os benchmarks de Cook, LE1, LE10, Lamé e da
  viga em balanço, com os números.
- [x] **AC-3** (REQ-028-09 a 12) Testes de `setup`: malhas importadas com
  cada tipo; a integração por atribuição; o aviso de malha não conforme;
  barras em nós de meio de aresta.
- [x] **AC-4** (REQ-028-13 a 17, NFR-028-04) Testes de `mesher`: elevação de
  regiões, sólidos varridos, superfícies e da pele; nós partilhados entre
  itens; os mapas com os meios de aresta; a qualidade; o tempo.
- [x] **AC-5** (REQ-028-18 a 22) Testes de `core`, `render` e `app`: tensões
  em todos os nós; a média nos nós; a subdivisão; o clique e as tabelas; o
  `.vtu`.
- [x] **AC-6** (REQ-028-24, 25) Testes de `io` (ida e volta, migração) e das
  traduções.
- [x] **AC-7** (NFR-028-03) O benchmark com os números em `tasks.md`.
- [ ] **AC-8** (REQ-028-23) Roteiro manual: um suporte de `SLICE`s malhado
  em Quadrática, analisado com Completa e Reduzida, com corte e deformada;
  uma malha `Tet10` importada; os 30 FPS.

## 6. Fora de escopo

- Nós de meio de aresta sobre a geometria curva (arcos, cilindros, splines)
  e a correção de elementos invertidos por isso: feature 029. Até lá, uma
  borda curva elevada fica na corda, com a mesma geometria da malha linear.
- Elevação para os tipos de Lagrange (`Quad9`, `Hex27`, `Wedge18`): só
  entram importados.
- Elementos de ordem 3 ou maior; `Pyramid14`.
- Elementos de barra quadráticos (`Line3`) na análise de barras.
- Cascas quadráticas (035) e elementos quadráticos térmicos (030).
- Integração seletiva, B-bar ou elementos mistos para incompressibilidade.

## 7. Requisitos globais relacionados

REQ-G-08, REQ-G-11, REQ-G-13, REQ-G-15, REQ-G-16, REQ-G-17, REQ-G-18,
REQ-G-20, REQ-G-22, REQ-G-23, REQ-G-24.

## 8. Questões em aberto

Decididas com o mantenedor em 2026-12-22:

- [x] Tipos: o conjunto completo (`Tri6`, `Quad8`, `Quad9`, `Tet10`, `Hex20`,
  `Hex27`, `Wedge15`, `Pyramid13`) e também o `Wedge18` (aprovado), que
  já tem funções de forma, para que as malhas importadas de Lagrange com
  prismas abram.
- [x] Origem das malhas: importadas e a elevação com nós retos no `MESH`.
- [x] Integração: completa por padrão, reduzida como opção por atribuição.
- [x] Resultados: campos subdivididos no viewport, valores em todos os nós.
