# ADR 0031 — Autovalores da análise modal por um Lanczos próprio

Status: aceita · Data: 2026-12-27

## Contexto

`architecture.md` previa o Spectra para K φ = ω² M φ, e o ADR 0007 deixou a
decisão para esta feature. O problema tem M semidefinida (rotações sem
inércia), autovalores repetidos (simetria), estruturas sem apoio, e modelos 3D
grandes, em que a fatoração direta do Eigen não cabe.

## Decisão

Um Lanczos em blocos com deslocamento e inversão, em `core/detail`, com
ortogonalização completa em M e reinício grosso, sobre a interface
`LinearSolver` que já existe: a LDLᵀ ou o gradiente conjugado da 025. Com a
LDLᵀ, a contagem de Sturm da 008c confirma que nenhum modo falta.

## Consequências

- Nenhuma dependência nova, e os modelos grandes usam o solver iterativo.
- O bloco e a contagem tratam as frequências repetidas.
- O algoritmo é mantido por nós: testado contra os autovalores densos.

## Alternativas

- Spectra — bom, mas sem blocos nem contagem; pediria o mesmo trabalho em volta
  e uma dependência a mais.
- Iteração de subespaço — mais simples, várias vezes mais soluções.
- LOBPCG — dispensa a solução interna, mas sofre com M semidefinida e com
  pré-condicionador fraco.
