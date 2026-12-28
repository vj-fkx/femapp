# ADR 0034 — Ligação de barras e cascas com sólidos

Status: aceito · Data: 2026-12-28 · Feature: 036

## Contexto

Os elementos 3D não têm giros, e a malha dos sólidos não divide nós com as barras
e regiões do desenho. É preciso passar forças e momentos sem malhas que casem.

## Decisão

Cada GDL ligado é uma combinação linear dos GDL de translação do sólido e é
**eliminado** das equações, elemento por elemento, na montagem.

A combinação vem de pontos na pegada do membro: na seção de uma viga, um
retângulo com os mesmos raios de giração; numa casca, a espessura vezes o trecho
de borda do nó. Em cada ponto interpola-se o movimento do sólido e ajusta-se, por
mínimos quadrados, um campo linear u₀ + H (x − x₀): u₀ dá as translações e H os
giros.

## Alternativas

- **Penalidade**: muda a rigidez, condiciona mal e pede um número ao usuário.
- **Multiplicadores de Lagrange**: a matriz deixa de ser definida positiva, e os
  dois solvers do produto a exigem.
- **Face rígida**: impede o efeito de Poisson e enrijece o sólido.
- **Malhas que casam**: não resolvem os giros e restringem o gerador de malha.

## Consequências

- A matriz continua simétrica e definida positiva; as reações continuam a vir das
  mesmas contas.
- Movimentos de corpo rígido e campos lineares passam exatos, e por isso as forças
  passadas estão em equilíbrio.
- Num nó que a malha já divide com o sólido, só os giros são eliminados; a
  translação é a do nó. Numa barra, a força entra num ponto só, e a deformação
  local depende da malha.
- Os elementos com nós ligados são montados em sequência, por não caberem nas
  cores da montagem paralela.
