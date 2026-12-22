# ADR 0026 — Superfícies no `SolidShape` e faces sem OpenCASCADE no mesher

Status: aceita · Data: 2026-12-21

## Contexto

A 027 traz a entidade superfície (uma casca aberta de faces de qualquer
forma) e a malha `Tri3`/`Quad4` dela e da pele dos sólidos. Duas perguntas
estruturais:

1. como guardar a superfície, que tem tudo o que um sólido tem (faces e
   arestas exatas, malha de exibição, isolinhas, registro, escolha) menos o
   volume fechado;
2. como o `mesher`, que não conhece o OpenCASCADE (ADR 0001, 0025), malha
   uma face curva recortada qualquer, que precisa de ponto, derivadas,
   projeção e das curvas das arestas no espaço paramétrico.

## Decisão

1. **A `SolidShape` guarda também cascas abertas.** A raiz passa a ser um
   `TopoDS_Shape` (sólido ou casca) com a marca de aberta; a `SurfaceEntity`
   é a forma partilhada mais as opções de malha (`SurfaceMeshOptions`), como
   o `SolidEntity` (ADR 0025). `bodyOf` dá a forma de qualquer um dos dois,
   e o `render` e a escolha usam só ela. As faces são índices na ordem de
   `solidMesh`, como nos sólidos.
2. **O `geom` entrega a topologia sem OpenCASCADE** (`ShellTopology`): por
   face, uma `FaceSurface` abstrata (ponto com derivadas até a segunda e
   projeção de um ponto) e os laços de usos de arestas, cada um com a curva
   da aresta no espaço paramétrico daquela face (`FaceCurve2d`, no mesmo
   parâmetro da curva 3D); por aresta, a `Curve` 3D ou o ponto de um polo.
   As implementações ficam em `geom/detail` sobre `Geom_Surface` e
   `Geom2d_Curve`, sem estado mutável, seguras entre threads.
3. **As superfícies dão elementos 2D de verdade na malha**, num grupo por
   entidade, inativos na análise até as cascas (035), com um aviso. As faces
   dos sólidos varridos continuam só no mapa (ADR 0025); uma superfície que
   coincide com uma delas ganha elementos sobre os mesmos nós.

## Consequências

- O desenho, a escolha, os snaps, o registro do projeto e a exportação STEP
  dos sólidos valem para as superfícies com poucas mudanças.
- `SolidShape::solid()` só vale para sólidos; o código que precisa de volume
  testa `isSolid` antes.
- O `mesher` pode malhar faces de teste analíticas (cilindro, esfera) sem o
  OpenCASCADE, e as do `geom` pela mesma interface.
- A malha de tetraedros (037) e as cascas (035) partem da mesma topologia.

## Alternativas consideradas

- Uma classe `SurfaceShape` separada — duplicaria os caches, o registro e o
  picker sem ganho.
- Uma superfície por face — um STEP de chapas viraria milhares de entidades;
  uma polilinha extrudada, várias.
- Malhar as faces dentro do `geom` com o `BRepMesh` — não dá conformidade
  controlada, tamanho, `Quad4` nem a qualidade exigida (REQ-027-15).
- Expor `Handle(Geom_Surface)` ao `mesher` — quebra a ADR 0001.
