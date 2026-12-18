# ADR 0022 — Qualidade da malha sem dependências novas

Status: aceita · Data: 2026-12-18

## Contexto

A 023 (mesh-quality) precisa de métricas de qualidade de todos os tipos de
elemento de área e de volume, de um histograma na interface e de colorir a
malha pela qualidade. Existem bibliotecas prontas: a Verdict (BSD, a das
métricas do VTK e do Cubit) e o Qt Charts para gráficos. O `render` hoje
depende só de `core` e `geom`.

## Decisão

1. As quatro métricas (jacobiano escalado, razão de aspecto, ângulo mínimo
   e máximo) são escritas no `mesher` (`mesh_quality.hpp`, com os cálculos
   por elemento em `detail/quality_kernels`). As definições seguem as da
   Verdict, normalizadas para 1 no elemento ideal, e ficam documentadas e
   testadas com valores à mão.
2. O histograma é um `QWidget` próprio, sem o Qt Charts.
3. O `render` continua sem depender do `mesher`. O `app` passa a ele um
   valor e uma marca (ruim, invertido) por elemento (`QualityDisplay`).
4. A qualidade não entra no arquivo de projeto: é recalculada a cada troca
   de malha. Os limites ficam nas configurações do programa (`QSettings`).

## Consequências

- Nenhuma dependência nova, nem mudança de licença ou de empacotamento.
- As fórmulas da pirâmide e do prisma são responsabilidade nossa. Os
  testes cobrem os ideais, os casos à mão e a invariância.
- Outras métricas da Verdict (skew, warping, taper) exigem código novo, se
  um dia forem pedidas.
- O formato de projeto fica na versão 7.

## Alternativas consideradas

- **Verdict como dependência:** licença compatível, mas uma dependência
  para quatro fórmulas curtas.
- **Qt Charts:** GPLv3 na versão aberta; proibido pela constituição (§8).
- **`render` ligado ao `mesher`:** quebraria o grafo de camadas da
  arquitetura.
- **Qualidade no projeto:** recalcular leva < 0,1 s por milhão de
  elementos; guardar só aumentaria o arquivo.
