# Arquivos de projeto de exemplo

Usados pelos testes de `io` (feature 014, T13), em `test_project_file.cpp`.
Todos partem do pórtico 2×2 da feature 010 já malhado, com um resultado
estático atual e um de flambagem desatualizado, gravado pela versão
`0.1.0` do programa.

| Arquivo | Conteúdo |
|---------|----------|
| `frame_v1.femapp`, `frame_v1.femapp.json` | O projeto na versão 1 do formato, binário e texto. Precisam continuar abrindo como estão (REQ-014-09); desde a feature 016 abrem migrados para a versão 2, com a camada "0" (REQ-016-36) |
| `frame_v2.femapp`, `frame_v2.femapp.json` | Feature 016: o mesmo projeto na versão 2, com um círculo, um arco, um arco de elipse, duas splines (uma racional), uma polilinha com arcos e uma entidade com cor própria, em três camadas além da "0": "Curves" (atual), "Splines" (bloqueada) e "Hidden" (invisível). Regravados, dão os mesmos bytes (REQ-016-35) |
| `frame_v3.femapp`, `frame_v3.femapp.json` | Feature 018: o projeto `dimensioned()` de `test_project_v3.cpp` (duas linhas, um círculo, o estilo "Metric" atual e três cotas associadas), gravado pelo código da versão 3 antes da 019 (programa `0.3.0`). Abrem migrados para a versão 4, com o World, sem UCS com nome e o REGION apagando as origens (REQ-019-30). Não podem mais ser gravados |
| `frame_v4.femapp`, `frame_v4.femapp.json` | Feature 019: o projeto `withRegions()` de `test_project_v4.cpp` (duas regiões, uma com furo e outra com um arco de elipse e uma spline racional; dois UCS com nome, um terceiro apagado; um UCS atual girado; o REGION mantendo as origens), gravado pelo código da versão 4 antes da 019b (programa `0.4.0`). Abrem migrados para a versão 5, sem sólidos e com o `SolidSettings` padrão (REQ-019b-26). Não podem mais ser gravados |
| `bad_truncated.femapp` | O binário cortado na metade |
| `bad_crc.femapp` | O binário com um bit trocado na parte dos blocos |
| `bad_syntax.femapp.json` | O texto com uma palavra solta, que não é JSON |
| `bad_missing_field.*` | Sem `/meshes/0/nodes/xyz` |
| `bad_wrong_type.*` | `/mesh/generation` como texto |
| `bad_blob.*` | `/meshes/0/nodes/xyz` sem a última coordenada |
| `bad_mesh_index.*` | O primeiro nó do primeiro elemento fora da malha |
| `bad_version_99.*` | A versão 99 do formato |

Os `bad_*` foram gravados na versão 1 e continuam assim: abrem migrados e
falham no mesmo ponto.

## Como regenerar

Os arquivos são gerados por testes ocultos e depois versionados:

```
build/dev/bin/test_io "[generate-project-data]"
build/dev/bin/test_io "[generate-project-defects]"
```

O primeiro grava os `frame_v2`; o segundo, os `bad_*` (na versão atual, o
que muda os bytes e as linhas esperados no teste). Os `frame_v1`, os
`frame_v3` e os `frame_v4` não podem mais ser gravados. Os `frame_v2` só devem ser regenerados por quem souber
que o formato da versão 2 não mudou: um arquivo antigo que deixa de abrir
pede uma versão nova do formato e o passo dela em `project_migration.cpp`.
