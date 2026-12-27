# ADR 0032 — Cada instante da resposta no tempo é um resultado estático completo

Status: aceita · Data: 2026-12-27

## Contexto

A resposta no tempo tem muitos instantes. Guardar só os deslocamentos ocupa
pouco, mas as tensões e os esforços teriam de ser recuperados ao mostrar, com o
modelo daquele momento: um resultado desatualizado ou de um projeto reaberto não
tem mais o modelo que o gerou.

## Decisão

Cada instante guardado leva um `StaticResult` completo, mais velocidades e
acelerações. O usuário escolhe de quantos em quantos passos guardar, e a análise
recusa antes de começar o que passaria de 4 GB.

## Consequências

- Tabelas, diagramas, vista, projeto e `.vtu` reaproveitam o código da estática.
- Um resultado se mostra inteiro sem o modelo, também depois de reabrir.
- Modelos grandes guardam poucos instantes.

## Alternativas

- Só deslocamentos, com a recuperação sob demanda: guardaria o modelo inteiro no
  resultado e no projeto.
- Tensões só nos instantes marcados: mais opções para o usuário entender.
