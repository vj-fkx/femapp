# Design — 033 modal-analysis

Status: aprovado · Data: 2026-12-27
Requisitos: [requirements.md](requirements.md) · ADR: [0031](../../decisions/0031-autovalores-lanczos-proprio.md)

## 1. Resumo

`core::runModal` monta K e M pelo `StaticProblem`, resolve com um Lanczos em
blocos com deslocamento e inversão (`detail/lanczos`) e recupera cada modo como
a flambagem. O resultado (`ModalResult`) entra no `CoreResult`, e a interface,
o projeto e o `.vtu` o tratam como tratam a flambagem.

## 2. Constituição

Sem dependência nova. `core` e `setup` sem Qt. Nada muda na estática, salvo o
peso das massas pontuais, que é novo.

## 3. Interfaces

```cpp
// modal_analysis.hpp
struct ModalOptions { StaticOptions base; int count = 10; MassKind mass = Consistent; double tolerance = 1e-8; };
struct VibrationMode {
    double frequency; // Hz
    std::vector<Eigen::Vector3d> displacements, rotations; std::vector<double> warping;
    std::vector<std::optional<BeamResult>> beams;
    Eigen::Vector3d participation, effectiveMass; // NaN: a direction the model does not have
};
struct ModalResult { std::vector<VibrationMode> modes; int rigidModes; double mass; Eigen::Vector3d centre; std::vector<ElementRole> roles; std::string note; };
Expected<ModalResult> runModal(const Model&, const ModalOptions& = {});

// model.hpp
struct NodalMass { NodeTarget nodes; double mass; Eigen::Vector3d inertia; }; // about x, y, z
```

`setup`: `AnalysisType::Modal`, `AnalysisSettings::frequencies` (10) e `mass`
(`MassChoice`), `ModalResult` no `CoreResult`, `NodalMassItem` no `Item`.

## 4. Decisões

### 4.1 O problema (REQ-033-01, 03, 07)

K do `StaticProblem::assemble()` (as cargas só mudam o lado direito, ignorado) e
M do `assembleMass()`. Apoios e recalques são GDL prescritos, em zero no modo.
O direto usa σ = 0 se cada pivô passar de 1e-12 da
sua diagonal; senão σ = −α, com α = 1e-9 vezes ΣK_ii/ΣM_ii das translações
(a maior razão K_ii/M_ii, a ideia inicial, fica muito acima das frequências
quando há uma barra quase sem massa), aumentado enquanto um pivô parecer
singular. K + αM é definida, e os corpos rígidos saem com ω² ≈ 0. O iterativo
usa sempre −α (1e-7), porque o CG não percebe que K é singular. Um GDL sem
rigidez nem massa fica preso, com uma nota (T02, 2026-12-27).

### 4.2 Lanczos (ADR 0031)

Blocos, produto interno em M, ortogonalização completa, reinício grosso. O
vetor inicial passa pelo operador, para ficar fora do núcleo de M (que pode ser
semidefinida: rotações sem inércia). O operador interno é `LinearSolver`: a
LDLᵀ, ou o gradiente conjugado com tolerância mais fina que a dos modos.

**Contagem (REQ-033-04):** com o solver direto, uma LDLᵀ indefinida de K − sM,
com s logo acima do último modo, conta os autovalores abaixo; se faltar, o
Lanczos continua com vetores novos ortogonais aos achados. Com o iterativo, uma
passada extra com vetores aleatórios defletidos, e uma nota se não confirmar.
O resíduo pedido aos modos é 1e-7: o erro em ω² vai com o quadrado dele.

### 4.3 Forma, participação e massa efetiva (REQ-033-05, 06)

Com φᵀMφ = 1 e r a translação unitária em todos os GDL, também os presos:
Γ = φᵀ M r (M com as linhas livres e todas as colunas) e m_ef = Γ². A soma
sobre todos os modos dá a massa total menos a que os apoios levam direto. No
axissimétrico só y é uma translação. A forma exibida é normalizada pela maior
translação, como na flambagem.

### 4.4 Massas pontuais (REQ-033-09)

`NodalMass` soma na diagonal de M (nas duas massas), na massa total e no centro,
e no peso próprio (m g) da estática. A inércia só vale onde o nó tem a rotação;
senão, aviso. Na `setup`, um item com alvos como os dos apoios.

### 4.5 Interface, projeto e `.vtu` (REQ-033-11 a 14)

Como a flambagem, com a tabela dos modos nova. A forma é "normalizada", sem
unidade. O projeto passa à versão 14. Rodar todos os casos com o tipo modal
calcula só o caso ativo.

## 5. Testes

| Teste | Requisitos |
|---|---|
| `test_lanczos.cpp`, `test_modal_analysis.cpp` | 01 a 08, 10, NFR-02, 04 |
| `test_modal_benchmarks.cpp` | NFR-01 |
| `test_nodal_mass.cpp` e os de `setup`, `io` e `app` | 09 |
| `test_analysis.cpp`, `test_analysis_text.cpp`, `test_results_model.cpp`, `test_result_view.cpp`, `test_modal_ui.cpp` | 10 a 12, 15 |
| `test_project_v14.cpp`, `test_vtu_export.cpp` | 13, 14 |
| `bench_modal` | NFR-03 |

## 6. Riscos

- A LDLᵀ do Eigen enche muito em 3D: acima de `kIterativeThreshold` GDL com
  sólidos, o iterativo (como na 025), sem a contagem de Sturm.
- Frequências muito próximas no fim da lista: calcular alguns modos a mais.
- O limite do iterativo é o da estática (5000 GDL com sólidos). Na modal a
  fatoração é reaproveitada em todas as soluções: um limite próprio, maior,
  é melhor em sólidos finos: a placa da FV52 em `Hex8` 20×20×4 (~6,6 mil GDL)
  levou 543 s com o iterativo e 46 s com o direto (o teste inteiro, em Debug).
  Fica para a 038, com a medida em Release.
- Vigas sobre fundação elástica: o campo da massa segue a fundação (032), e as
  massas efetivas só somam a total com a malha refinada.
