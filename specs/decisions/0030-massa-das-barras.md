# ADR 0030 — Massa das barras: condensada como a rigidez, concentrada por nó

Status: aceita · Data: 2026-12-26

## Contexto

As vigas têm liberações, molas, excentricidades e empenamento, condensados
dentro do elemento. A massa (032) precisa ser coerente com essa condensação. E
a massa concentrada de uma barra inclinada não é diagonal nos eixos globais: a
inércia de torção tem direção.

## Decisão

1. A massa consistente usa o campo estático exato do elemento descarregado, com
   a mesma transformação da rigidez (Ritz; condensação de Guyan).
2. A concentrada é um corpo rígido em cada nó: sem termos entre nós, com um
   bloco por nó. Só é diagonal nos sólidos e nas treliças.
3. A inércia rotatória de flexão acompanha a teoria: Timoshenko sim,
   Euler-Bernoulli não.

## Consequências

- O movimento rígido é exato também com excentricidades.
- Um método explícito teria de inverter blocos 6×6 por nó, e não uma diagonal.
  Newmark (034) é implícito e não precisa disso.
- As frequências de Euler-Bernoulli batem com as fórmulas clássicas.

## Alternativas

- Uma inércia de flexão artificial (ρA L³/78) em todas as vigas: só fica em
  Euler-Bernoulli, que sem ela teria zeros; em Timoshenko, piorava o erro.
- Descartar os termos fora da diagonal: a torção de um eixo inclinado não
  converge para a solução exata.
- Matriz de rigidez dinâmica exata K(ω): exige outro método de autovalores.
