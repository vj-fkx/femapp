# ADR 0016 — As cotas como entidades associativas, com geometria derivada

Status: aceita · Data: 2026-12-11

## Contexto

A 018 traz as cotas do AutoCAD (linear, alinhada, angular, de raio e de
diâmetro). O mantenedor decidiu em 2026-12-10 que elas são entidades
salvas no projeto, associativas, com uma tabela de estilos com nome
(requirements 018 §1). Até aqui, toda entidade do `Drawing` era uma curva
(ou um ponto) que a malha, os snaps e os cortes usam, e o texto só existia
na sobreposição de tela do `render`, pelo `QPainter`.

Três forças: o `geom` não usa Qt, mas precisa saber o tamanho do texto
(para saber se ele cabe e para a seleção); o texto de uma cota fica num
plano em 3D, com altura em unidades do desenho; e uma cota precisa seguir
cada edição das entidades a que está presa, no mesmo passo do desfazer.

## Decisão

- **A cota é um tipo do `EntityShape`** (`DimensionEntity`), com ID,
  camada e cor como as outras entidades. Os módulos que só querem curvas
  (malha, snaps, cortes, offset, cantos, JOIN, EXPLODE, o modelo) a deixam
  de fora.
- **A entidade guarda uma geometria derivada** (trechos e triângulos),
  refeita em `geom` a partir dos dados de definição e do estilo, e não
  gravada no arquivo. O `render`, a seleção e a exportação para DXF (020)
  só leem essa geometria.
- **O texto é traçado por uma fonte de traços própria** em `geom`
  (licença MIT do projeto), em vez das fontes do sistema.
- **A associação é dado da cota** (uma âncora por origem: entidade e ponto)
  e é mantida por uma função pura, `followDimensions(drawing, edit)`, que a
  `CommandSession` aplica depois de cada edição de um comando, dentro do
  mesmo `DrawingEdit`. Ela segue a linhagem da ADR 0015 e as cópias, que o
  `DrawingEdit` passa a registrar.
- **Os estilos são uma tabela do `Drawing`**, feita como a das camadas
  (ADR 0014 e 016), e mudam pelo `DrawingEdit`.
- **O `Drawing` ganha a `geometryRevision`**, que não avança com uma
  edição só de cotas, para a malha e os resultados não ficarem
  desatualizados por elas.
- **O projeto vai à versão 3** do formato, com a migração da versão 2.

## Consequências

- Toda `std::visit` sobre `EntityShape` ganha um caso; o compilador aponta
  todos.
- O caminho de desenho e de seleção das linhas serve às cotas sem
  mudança; só as setas pedem um pipeline de triângulos no `DrawingGpu`.
- A aparência do texto é igual nas três plataformas e independe das fontes
  instaladas, mas é a de uma fonte de traços (como a `simplex` do
  AutoCAD), não a de uma fonte da interface.
- Um comando que edita entidades fora da `CommandSession` precisa chamar
  `followDimensions` por conta própria; hoje só a sessão edita geometria.
- Quem lia `Drawing::revision()` para saber se a geometria mudou (a malha
  da 009 e os resultados da 011) passa a ler `geometryRevision()`.

## Alternativas consideradas

- Texto pelo `QPainter` na tela — sem plano em 3D, sem largura em `geom`.
- Contornos das fontes do sistema, triangulados — varia por plataforma e
  precisa de triangulação com buracos (022).
- Fonte Hershey — tem uma nota de distribuição própria, não MIT.
- Calcular a geometria só ao desenhar — todas as chamadas de `segmentsOf`
  precisariam do estilo do `Drawing`.
- Associação viva por ponteiros ou callbacks — quebra o `Drawing` como
  valor e o desfazer por `DrawingEdit`.
