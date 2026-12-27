# Design — 032 mass-matrices

Status: aprovado · Data: 2026-12-26
Requisitos: [requirements.md](requirements.md) · ADR: [0030](../../decisions/0030-massa-das-barras.md)

## 1. Resumo

`ElementFormulation` ganha `mass()`, ao lado de `compute()`. Cada formulação dá
a sua massa consistente ou concentrada, nos mesmos GDL e na mesma ordem da
rigidez. `assembleMass` monta como `assemble`, com as mesmas cores.

## 2. Constituição

Só `core`, sem Qt e sem dependência nova. Nada muda na rigidez nem nos
resultados estáticos. Correção numérica: movimentos rígidos e soluções exatas.

## 3. Interfaces

```cpp
// element_formulation.hpp
enum class MassKind : std::uint8_t { Consistent, Lumped };
virtual Expected<void> mass(const ElementNodes&, ElementIndex, MassKind,
                            Eigen::Ref<Eigen::MatrixXd> matrix) const; // zeroed by the caller

// assembler.hpp
Expected<SparseMatrix> assembleMass(const Mesh&, const DofMap&, std::span<const ElementSet>,
                                    MassKind, int threads = 0, const RunControl* = nullptr);

// mass_matrix.hpp
struct MassSummary { double mass; Eigen::Vector3d centre; };
Expected<MassSummary> massSummary(const Model&, int threads = 0);

// element_integration.hpp
std::span<const QuadraturePoint> massRule(ElementType, bool axisymmetric = false);
```

Dados novos: `BarData::massPerLength`, `BeamData::mass` (`BeamMass`: `line` = ρA,
`rotaryY` = ρIy, `rotaryZ` = ρIz, `polar` = ρ(Iy + Iz), `warping` = ρIw),
`PlaneData::density`, `SolidData::density`. O `StaticProblem` ganha
`assembleMass(kind)` e `checkMass()`.

## 4. Decisões

### 4.1 Sólidos (REQ-032-01, 02)

M = ∫ρ N_a N_b dV, o mesmo bloco escalar em cada direção. `massRule` integra
NᵀN exatamente num elemento de lados retos (a regra da rigidez pode ser pobre:
`Tet4` com 1 ponto, `Tri6` com 3). As pirâmides usam Gauss colapsado. Os modos
incompatíveis não têm massa.

**Concentrada:** Hinton-Rock-Zienkiewicz (HRZ): a diagonal da consistente,
escalada para dar a massa do elemento. É sempre positiva; a soma das linhas não
serve (dá zero ou negativo nos cantos dos quadráticos).

Medido (T02): a consistente converge por cima em ω², na ordem 2 (lineares) e 4
(quadráticos). A HRZ é de ordem 2 em `Quad8`, `Hex20` e `Tet10`, e só converge
se a malha refinar também na seção; em `Quad9` é de ordem 4. A 033 deve usar a
consistente por padrão. Num elemento quadrático curvo a regra não é exata termo
a termo (até 0,19% num setor de 25°), mas a massa do elemento é (1e-12).

### 4.2 Barras e vigas (REQ-032-03 a 06; ADR 0030)

- Os GDL do comprimento flexível vêm dos GDL dos nós por d = S u, com S da
  condensação da rigidez **sem cargas e sem estado de referência**
  (liberações, molas, empenamento, excentricidades). Então M = Sᵀ M_f S.
- M_f = ∫ Hᵀ diag(ρA, ρA, ρA, ρIp, ρIy, ρIz [, ρIw]) H ds, com H o campo do
  centroide nos eixos principais: `planeShape` na reta, os estados do motor
  exato no arco e no empenamento, as funções quadráticas na isoparamétrica.
  Os GDL são do centroide, então ρIp é em torno do centroide e o acoplamento
  com o centro de cisalhamento já está no campo.
- ρIy e ρIz só com o cisalhamento da teoria (Timoshenko). A viga
  isoparamétrica de Euler-Bernoulli também os deixa de fora.
- **Concentrada:** um corpo rígido por nó. Cada ponta leva metade da massa
  (a isoparamétrica, ∫N_i ds por nó), a torção ρIp e o ρIw no mesmo
  comprimento. Na flexão, Timoshenko leva só ρI do comprimento (ordem 4 em
  ω²). Euler-Bernoulli não tem inércia rotatória, e leva ρA L³/78 (HRZ da viga
  cúbica) para a matriz ficar definida; o termo some com o refino, na ordem 2.
  O ρIw de uma ponta livre ou com mola, sem GDL de empenamento no nó, vai para
  outro GDL de empenamento do elemento, se houver; a ponta restringida não o
  tem (medido na T04, 2026-12-26). Vai aos eixos globais e
  ao nó pela excentricidade: um bloco 6×6 por nó, sem termos entre nós. As
  liberações não a mudam.

### 4.3 Montagem (REQ-032-08)

O mesmo triângulo inferior nos GDL livres. Na concentrada, o padrão só tem os
pares do mesmo nó.

### 4.4 Massa total e centro (REQ-032-10)

Dos movimentos rígidos na massa consistente dos elementos, com todos os GDL e
sem as fundações elásticas nem as ligações de extremidade: não têm massa, e a
fundação encurva o campo das vigas exatas (com βL = 3, uma translação só
mobiliza 56% da massa; as frequências continuam certas). No
axissimétrico o centro fica no eixo.

## 5. Erros

| Caso | Mensagem |
|---|---|
| ρ ausente | `Material "x": the density must be given for the mass.` |
| Massa total zero | `The model has no mass: every density is zero.` |
| Formulação sem massa | `This element has no mass matrix.` |

## 6. Testes

| Teste | Requisitos |
|---|---|
| `test_mass_continuum.cpp` | REQ-032-01, 02, 07, NFR-01 |
| `test_mass_beam.cpp` | REQ-032-03 a 07, 11, NFR-01, 02 |
| `test_mass_beam_curved.cpp` | REQ-032-04 a 07, 11, NFR-01, 02 |
| `test_mass_assembly.cpp` | REQ-032-07 a 10, NFR-04 |
| `test_mass_frequencies.cpp` | NFR-02 (sólidos) |
| `bench_mass` | NFR-03 |

## 7. Riscos

- Massa consistente com liberações: a condensação estática (Guyan) é exata no
  limite do refino e tem o erro do próprio elemento numa barra só.
- A viga reta de Timoshenko e a de arco têm a distorção constante no elemento:
  ordem 2 em ω² (medido na T03). A isoparamétrica é de ordem 4.
- Na concentrada, se todas as pontas com empenamento forem livres, não há GDL
  para o ρIw: na seção do teste, ω² fica 2,2% alto e o refino não corrige. A
  consistente está certa.
- GDL com rigidez e sem massa (rotações em Euler-Bernoulli com ρ = 0): a 033
  resolve com deslocamento e inversão, que aceita M semidefinida.
