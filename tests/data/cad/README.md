# Arquivos de CAD dos testes (feature 020)

Os arquivos STEP e IGES dos testes são, na maioria, gerados no build pelo
`tests/tools/make_cad_fixtures.cpp` (com o próprio OpenCASCADE), em
`build/<preset>/tests/cad_fixtures`. Ficam aqui só os que o OpenCASCADE não
escreve, feitos à mão:

- `offset.step` — uma `OFFSET_CURVE_3D` (distância 1, direção de referência
  Z) da Bézier (20,20)(25,30)(30,20). Os escritores do OCCT gravam a curva
  offset já convertida em B-spline, então ela não sai do gerador.
- `open_solid.step` — um `MANIFOLD_SOLID_BREP` sobre um `CLOSED_SHELL` de 5
  faces (a caixa sem a tampa), o produto "lid-less": um sólido que não tem
  reparo. O leitor do OCCT já o entrega como as suas faces.

Os DXF dos testes ficam em `tests/data/dxf/`, gerados pelo `make.py` de lá.
