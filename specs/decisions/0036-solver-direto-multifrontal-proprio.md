# ADR 0036 — Solver direto multifrontal próprio

Status: aceita · Data: 2026-12-29

## Contexto

O `SimplicialLDLT` do Eigen é sequencial e escalar: 41,7 s para 34 914 GDL de
sólidos. O mantenedor prefere o solver direto, que não depende de convergência.
A flambagem e a modal precisam da inércia (pivôs negativos).

## Decisão

Fatoração LDLᵀ multifrontal própria em `core`, com dissecção aninhada própria,
núcleo denso com AVX2 escolhido em tempo de execução e TBB. A interface do
`SparseCholesky` não muda.

## Consequências

- Todas as análises usam os núcleos sem mudança nos chamadores.
- Código numérico próprio a manter; testes contra o Eigen, que continua no projeto.
- A pilha de frentes usa memória além do fator; a estimativa a inclui.

## Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| CHOLMOD supernodal | GPL, proibida pela licença do projeto |
| Intel MKL PARDISO | proprietária, grande, sem macOS ARM |
| MUMPS | precisa de Fortran e BLAS nas três plataformas |
| METIS para a ordenação | dependência nova para algumas centenas de linhas; pode entrar depois |
| Direto na GPU | precisão dupla lenta nas placas de consumo |
