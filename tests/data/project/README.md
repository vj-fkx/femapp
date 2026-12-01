# Arquivos de projeto de exemplo

Usados pelos testes de `io` (feature 014, T13), em `test_project_file.cpp`.
Todos partem do pórtico 2×2 da feature 010 já malhado, com um resultado
estático atual e um de flambagem desatualizado, gravado pela versão
`0.1.0` do programa.

| Arquivo | Conteúdo |
|---------|----------|
| `frame_v1.femapp`, `frame_v1.femapp.json` | O projeto na versão 1 do formato, binário e texto. Precisam continuar abrindo como estão (REQ-014-09) |
| `bad_truncated.femapp` | O binário cortado na metade |
| `bad_crc.femapp` | O binário com um bit trocado na parte dos blocos |
| `bad_syntax.femapp.json` | O texto com uma palavra solta, que não é JSON |
| `bad_missing_field.*` | Sem `/meshes/0/nodes/xyz` |
| `bad_wrong_type.*` | `/mesh/generation` como texto |
| `bad_blob.*` | `/meshes/0/nodes/xyz` sem a última coordenada |
| `bad_mesh_index.*` | O primeiro nó do primeiro elemento fora da malha |
| `bad_version_99.*` | A versão 99 do formato |

## Como regenerar

Os arquivos são gerados por um teste oculto e depois versionados:

```
build/dev/bin/test_io "[generate-project-data]"
```

Os `frame_v1` só devem ser regenerados por quem souber que o formato da
versão 1 não mudou: um arquivo antigo que deixa de abrir pede uma versão
nova do formato e o passo dela em `project_migration.cpp`.
