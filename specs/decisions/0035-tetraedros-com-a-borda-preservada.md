# ADR 0035 — Tetraedros próprios com a borda preservada

Status: aceito · Data: 2026-12-29 · Feature: 037

## Contexto

O TetGen e o Gmsh são GPL/AGPL (constituição §8.3), e o gerador de malha é nosso por
decisão do mantenedor (§7.3). Uma triangulação de Delaunay dos nós da borda não
contém, em geral, as arestas e as faces dela. Os nós da borda são partilhados com
outras malhas e não podem mudar.

## Decisão

1. Delaunay incremental (Bowyer–Watson) com `orient3d` e `insphere` exatos e os
   empates desfeitos por perturbação simbólica.
2. As arestas e faces que faltam vêm primeiro por trocas (2-3, 3-2) e depois por
   pontos de Steiner onde a triangulação as cruza. O número de pontos é finito.
3. Cada ponto de Steiner sai da borda para dentro. Os tetraedros dele enxergam
   as faces opostas com volume positivo; por isso existe sempre um deslocamento
   pequeno para dentro que mantém tudo positivo e refaz o triângulo original.
4. Um quadrilátero de um vizinho varrido entra como dois triângulos. No fim, um
   ponto perto da diagonal, com o mesmo argumento, a troca por uma pirâmide.
5. O refinamento só põe pontos no interior; depois, trocas e movimento de nós.

## Consequências

- Cada sólido é independente dos outros: em paralelo e determinístico.
- A qualidade junto à borda é limitada pela da pele.
- Volumes positivos e borda igual à pele bastam para a malha ser válida.

## Alternativas

- Dividir a borda (Delaunay conforme): quebraria a ligação com os vizinhos.
- Frente de avanço: sem garantia de fechar.
