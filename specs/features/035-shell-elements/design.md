# Design — 035 shell-elements

Status: aprovado · Data: 2026-12-28
Requisitos: [requirements.md](requirements.md) · ADR: [0033](../../decisions/0033-formulacao-das-cascas.md)

## 1. Resumo

`core::ShellElement` entra como mais uma `ElementFormulation` no
`StaticProblem`, e por isso a estática, a modal e a transiente a recebem sem
mudar de estrutura. O resultado guarda esforços por nó de elemento numa tabela
plana (ADR 0027). A `setup` ganha a atribuição de casca e o alvo de borda de
superfície; a vista reaproveita a cena dos elementos 2D, que já é 3D.

## 2. Constituição

Sem dependência nova. `core`, `mesher`, `setup` e `io` sem Qt. Cada fórmula
verificada contra solução exata ou publicada.

## 3. Interfaces (o esqueleto da T01)

- `core/shell.hpp`: `ShellTensor` (8 componentes), `ShellSide`, `ShellFrame`,
  `shellFrame`, `surfaceStress`, `surfaceStrain`.
- `core/shell_element.hpp`: `ShellData`, `ShellEdge`, `ShellElement`,
  `appendShellResult`, `shellSpringForces`.
- `core/model.hpp`: `ShellAssignment`, `ShellLoad`, `ShellEdgeLoad`,
  `ShellSpring`, `ShellGradient`.
- `core/static_analysis.hpp`: `StaticResult::shells`, `shellGroup`,
  `shellThickness`, `shellFrames`.
- `core/result_sampling.hpp`: `ResultQuantity` `Nxx` … `Vyz`; `isShellQuantity`.
- `mesher`: `SurfaceEdgeOrigin`, `LineMeshMap::surfaceEdges`.
- `setup/document.hpp`: `ShellAssignmentItem`, `SurfaceEdgeTarget`,
  `Targets::surfaceEdges`, `ShellEdgeLoad`, `ShellGradient` nas `Action`.

## 4. Decisões

### 4.1 Elemento (REQ-035-01, 02)

`u(ξ,η,ζ) = Σ Nᵢ (uᵢ + ζ t/2 θᵢ × nᵢ)`. As deformações covariantes da superfície
média são levadas ao triedro local de cada ponto; a parte linear em ζ inclui a
curvatura do quadrilátero empenado. Integração 2×2 (`Quad4`) e 7 pontos (`Tri3`, por causa da bolha cúbica),
analítica em ζ. A penalidade do giro, γ G t, usa o γ escolhido na T02 por medida:
o menor que não altera o teste da malha, não trava a membrana de Cook e não
enfraquece uma casca torcida; o valor e a medida vão no código. O pivô da
condensação da bolha e dos modos é verificado.

### 4.2 Eixos locais (REQ-035-09)

n é a normal do elemento (invertida se a atribuição pedir); x é a projeção da
referência (X global por padrão) no plano tangente; y = n × x. Se a referência
faz menos de 0,6° com n, usa-se Y global (ou Z, se a referência for Y). O
resultado guarda x e n por elemento, tomados no centro; no `Quad4` empenado os
nós usam a mesma regra com a normal do nó.

### 4.3 Sinais (REQ-035-09, 10)

σ(z) = N/t + 12 M z/t³, com z a favor de n: M positivo traciona o topo
(z = +t/2). Vx e Vy são ∫τxz dz e ∫τyz dz; as tensões nas faces não incluem o
cortante transversal, que ali é nulo. No meio, σ = N/t. As deformações são as
totais, com as térmicas.

### 4.4 Cargas (REQ-035-04, 05)

Pressão p: força −p n por área, com a normal **já invertida** pela atribuição.
Força por área: global. Borda: por comprimento, na direção do lado; os eixos
locais são (m para fora do elemento no plano, t ao longo do lado, n), e o momento
é em torno de t. Um lado de dois elementos recebe a carga uma vez, no de menor
índice. O gradiente é dT/dz ao longo de n. As cargas consistentes não põem
momentos nos giros por causa da força por área.

### 4.5 Validação (REQ-035-03, 07, 08)

`shellOwner` por elemento nas tabelas. Uma casca faz os seus nós terem os 6 GDL.
Um elemento dobrado (jacobiano que troca de sinal em relação à normal do centro)
ou de área nula é erro. Malhas com sólidos: as cascas valem; os sólidos com
atribuição junto delas são recusados.

### 4.6 Alvos (REQ-035-06, 13)

As bordas de uma superfície têm o número de `shellTopology().edges`. O mesher
grava os nós de cada uma, em ordem. Uma derivação `Faces` da entidade deixa os
alvos de borda perdidos (`kLostEdge`); mover, girar e copiar os mantêm. Faces de
superfície usam o `SolidFaceTarget`, que deixa de ser recusado quando a superfície
tem casca. O aviso `SurfaceTarget` fica para o que não tem sentido numa
superfície, ou numa que não tem casca.

### 4.7 Resultados (REQ-035-10 a 12)

`planeCorners` passa a incluir as cascas, e `planeField` e `cornerValue` recebem
o lado. A média usa grupos de elementos ligados por normais e eixos x a menos de
20° entre si em cada nó, na ordem dos elementos (o mesmo para qualquer número de threads).
As cenas, a consulta e os extremos seguem sem mudar de forma.

### 4.8 Projeto (REQ-035-14)

Versão 16. O que é novo só é gravado quando existe. No `.vtu`, um ponto guarda um
só valor: nas dobras e entre atribuições a média no nó não existe (NaN), e os
valores por célula são os completos.

## 5. Testes

| Teste | Requisitos |
|---|---|
| `test_shell_element.cpp`, `test_shell_patch.cpp` | 01, 02, 04, 05, 09, NFR-01 |
| `test_shell_benchmarks.cpp` | NFR-02 a 04 |
| `test_shell_analysis.cpp` | 03 a 05, 07, 08, 10, 11, NFR-06 |
| `test_build_shell.cpp`, `test_follow_entities.cpp`, `test_drawing_mesher_surface.cpp` | 03 a 07, 13 |
| `test_shell_ui.cpp`, `test_plane_scene.cpp`, `test_symbol_builder.cpp` | 10, 12, 16 |
| `test_project_v16.cpp`, `test_vtu_export.cpp` | 14, 15 |
| `bench_shell` | NFR-05 |

## 6. Riscos

- Cascas muito finas condicionam mal o sistema: o solver direto é o padrão, e os
  testes vão até t/L = 1/10000.
- O travamento de membrana do `Quad4` muito curvo e distorcido: o hemisfério e a
  viga torcida o medem.
- Médias em malhas com normais opostas: o agrupamento por normal as separa, e a
  tensão no topo muda de lado; a vista desenha a normal, e a atribuição a inverte.
