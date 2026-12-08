# ADR 0015 — A linhagem das entidades segue para os alvos do modelo

Status: aceita · Data: 2026-12-08

## Contexto

As atribuições do modelo (010) apontam para os IDs das entidades do desenho:
seções, detalhes de viga, apoios e cargas. A 017 traz edições que dividem uma
entidade em peças (TRIM no meio, EXPLODE), juntam várias numa (JOIN) ou criam
uma ponte entre duas (FILLET, CHAMFER). O mantenedor decidiu que as
atribuições acompanham as peças (REQ-017-29 a 31), num só passo do desfazer
(REQ-017-32).

`geom`, onde ficam os comandos, não pode depender de `setup`, onde fica o
documento (architecture §2). Até aqui, cada edição do desenho era só um
`DrawingEdit`, e o documento não sabia de onde vinha uma entidade nova.

## Decisão

- O `geom::DrawingEdit` ganha a lista `derived` de `Derivation`s: a peça de
  qual entidade, as entidades absorvidas por qual, a ponte entre quais. O
  `apply` e o `revert` do desenho a ignoram.
- `setup::followEntities(document, derived)` traduz a linhagem numa
  `DocumentEdit` e num relatório de avisos. `setup` já depende de `geom`.
- O `app` empurra a edição do desenho e a do documento como um
  `QUndoCommand` pai com dois filhos, na pilha compartilhada.
- As cópias não têm linhagem e não ganham atribuições.

## Consequências

- `geom` continua sem saber do modelo, e a regra das atribuições é testada
  em `setup` sem interface.
- Toda edição nova que divide ou junta entidades precisa declarar a
  linhagem. Uma que esqueça perde as atribuições das peças sem erro, e os
  testes de cada comando conferem a linhagem.
- O arquivo de projeto não muda: a linhagem só vive no passo do desfazer.
- A importação DXF (020) e as regiões (019), que também criam entidades a
  partir de outras, podem usar o mesmo caminho.

## Alternativas consideradas

- `geom` mudar o documento por uma interface abstrata (um observador) —
  uma dependência de chamada de volta escondida, e o desfazer teria de
  saber de dois documentos dentro de `geom`.
- Um sinal à parte "entidade dividida" no `app` — duas listas que o
  desfazer teria de manter juntas.
- Recusar dividir ou juntar entidades com atribuições — descartado pelo
  mantenedor na questão em aberto.
