# ADR 0024 — Gradientes conjugados próprios com TBB e plano de corte na CPU

Status: aceita · Data: 2026-12-18

## Contexto

A 025 traz modelos 3D de até 1 milhão de GDL. O solver direto da 006
(`SimplicialLDLT`, sequencial) não dá conta: o preenchimento em 3D cresce
muito mais que em 2D. O REQ-G-22 pede todos os núcleos. O Eigen tem um
`ConjugateGradient`, mas só paraleliza o produto matriz-vetor com OpenMP e
com a matriz cheia em linhas; o projeto usa TBB (montagem da 006) e não
liga OpenMP. A 025 também pede um plano de corte com as tensões no
interior, movido a 30 FPS em 1 milhão de elementos.

## Decisão

1. **Solver iterativo próprio** em `core` (`IterativeSolver`, atrás da
   `LinearSolver` da 006): gradientes conjugados pré-condicionados, com a
   matriz **cheia em CSR por linhas** (montada do triângulo inferior uma
   vez), produto matriz-vetor e produtos internos em paralelo com TBB
   (redução em blocos fixos, para o resultado não depender do número de
   threads além do arredondamento da tolerância). Pré-condicionador
   **Jacobi por blocos 3×3 nodais** (inversa de cada bloco do nó), paralelo
   e barato; o incompleto de Cholesky fica como alternativa medida no
   benchmark, não exposta ao usuário.
2. **Escolha automática** pela quantidade de GDL de modelos com elementos
   3D (limite medido no benchmark e fixado no código), com a escolha manual
   nas configurações da análise.
3. **Plano de corte na CPU**: a seção é calculada numa thread de trabalho
   (cada elemento cortado é dividido em tetraedros pelos cantos; a seção
   de cada tetraedro, um triângulo ou um quadrilátero, com pesos de
   interpolação entre cantos); a GPU recebe os triângulos com os pesos já
   aplicados. A superfície externa é recortada no fragment shader por um
   plano (descarte). A troca de grandeza reaplica os pesos sem recortar.
   Ao arrastar, a última posição pedida vence (as intermediárias são
   descartadas).

## Consequências

- Nenhuma dependência nova; a matriz cheia custa o dobro de memória da
  triangular (≈ 1 GB para 1 milhão de GDL de `Hex8`), dentro dos 8 GB.
- Jacobi por blocos converge devagar em malhas finas e alongadas; o número
  de iterações e o tempo ficam registrados (NFR-025-01). A meta de 60 s é
  cobrada na 038, que pode trazer um multigrid ou um solver externo atrás
  da mesma interface.
- O corte não exige shader de geometria nem computação na GPU (RHI sem
  compute obrigatório em todos os backends).
- Um mecanismo não é achado pelo iterativo como pelo direto (sem pivôs):
  detecta-se pela curvatura não positiva (pᵀKp ≤ 0) ou pela estagnação, e
  a mensagem aponta o nó e a direção de maior deslocamento da última
  iteração, como provável.

## Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| `Eigen::ConjugateGradient` | Paralelo só com OpenMP e matriz por linhas; o projeto usa TBB. |
| Multigrid algébrico agora | Ganho grande, mas é uma feature por si; fica para a 038 atrás da mesma interface. |
| PARDISO/MUMPS | Dependência nova (licença, empacotamento nas três plataformas); 038. |
| Corte na GPU (compute ou geometria) | Compute não é garantido em todos os backends da RHI; geometria não existe em Metal. |
