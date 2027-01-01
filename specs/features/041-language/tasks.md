# Tarefas — 041 language

Status: concluída
Requisitos: [requirements.md](requirements.md) (o design está na seção 6)

- [x] **T01** Idioma guardado e aplicado na abertura — `src/app/language.*`, `main.cpp` — cobre: REQ-041-01, 03, 05
- [x] **T02** Tools ▸ Language — `main_window.*` — cobre: REQ-041-02, 03
- [x] **T03** Tradução dos textos que faltavam — `i18n/femapp_pt_BR.ts` — cobre: REQ-041-04, 06
- [x] **T04** Mensagens dos módulos sem Qt — `engine_text.*`; categorias da NBR 8681 em inglês no `setup` — cobre: REQ-041-04
- [x] **T05** Testes — `tests/unit/app_widgets/test_language.cpp` — cobre: todos
- [x] **T90** Build e testes verdes nas três plataformas (CI)
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-041-01, 03, 05 | T01, T02 | `test_language.cpp` |
| REQ-041-02 | T02 | `test_language.cpp` |
| REQ-041-04, 06 | T03, T04 | `test_language.cpp` |
