# ADR 0037 — Gradientes conjugados na GPU pelo Qt RHI

Status: aceita · Data: 2026-12-29

## Contexto

O solver iterativo é limitado pela banda de memória. Uma GPU comum tem várias
vezes a do processador. A constituição só admite GPU pela Qt RHI e proíbe GPU no
`core`. O ADR 0024 já previa um reforço do iterativo na 038.

## Decisão

O `core` define a interface `SparseAccelerator`; o `render` a implementa com
compute shaders do QRhi, em precisão simples. A CPU corrige e confere o resíduo
em precisão dupla. Qualquer falha volta à CPU.

## Consequências

- Vale para placas de qualquer fabricante, sem dependência nova.
- Precisão simples exige refino; matrizes muito mal condicionadas vão para a CPU.
- Em máquinas sem compute shaders, nada muda.

## Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| CUDA / cuDSS | só NVIDIA, proprietária |
| OpenCL | outra dependência e outro caminho de GPU, sem apoio no macOS |
| Vulkan direto | proibido fora do RHI; MoltenVK no macOS |
