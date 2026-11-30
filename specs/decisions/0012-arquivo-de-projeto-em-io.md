# ADR 0012 — O arquivo de projeto no `io`, sobre `setup` e `mesher`, com nlohmann/json

Status: aceita; o formato (JSON com base64) foi revisto pela ADR 0013 · Data: 2026-11-30

## Contexto

A feature 014 grava e lê o projeto inteiro (`.femapp`). O projeto inclui:

- o desenho (`geom::Drawing`);
- o documento do modelo (`setup::Document`);
- a malha com o mapa para o desenho (`core::Mesh`, `mesher::LineMeshMap`);
- os resultados (`setup::AnalysisResult`, com os tipos de resultado do
  `core`).

Ela também exporta a malha e os resultados em VTK `.vtu`.

A arquitetura já reserva ao `io` o `ProjectFile` e o `VtuWriter`, e o
nlohmann/json para o arquivo de projeto. Pelo grafo atual, porém, o `io`
só depende do `core`, e o `setup` não tem dependentes além do `app`
(ADR 0010).

Há duas outras escolhas a fazer:

- **Os resultados das barras.** Um resultado guarda, por barra, um
  `core::BeamResult`, que avalia os esforços e a deformada em qualquer
  ponto (012, 013). Ele depende dos dados internos da barra: rigidezes,
  cargas do vão, o motor exato e o estado de referência da segunda ordem.
  Para abri-lo sem refazer a análise (REQ-014-03), é preciso gravar esses
  dados ou recalculá-los.
- **O formato.** O REQ-014-04 pede um JSON único, com os arrays grandes em
  binário base64.

## Decisão

- **O `io` passa a depender de `geom`, `mesher` e `setup`**, além do
  `core`. Ele continua sem Qt, e o `check_no_qt_includes` passa a cobri-lo.
  Só o `app` depende do `io`.
- **O nlohmann/json 3.12 (MIT, só cabeçalhos, pelo vcpkg)** entra como
  dependência pública do `io`, porque a vista vai no `Project` como um
  `nlohmann::json`. O `app` grava a vista, que é dele.
- **O `BeamResult` é gravado inteiro.** O `core` ganha um acessor
  `BeamResult::data()`. O `io` grava e lê cada campo dos dados, com o
  estado de referência (compartilhado entre o resultado e os modos)
  gravado uma vez por ponteiro. Nada é recalculado ao abrir, e os números
  voltam bit a bit.
- **O formato é um JSON** com `"formatVersion"` (1).
  - Os arrays numéricos grandes vão como blobs
    `{"type": "f64", "count": n, "base64": "..."}`, em little-endian.
  - As enumerações vão como nomes (`"Beam3D"`), não como números.
  - Os números não finitos fora dos blobs (como as molas rígidas, `kRigid`
    = ∞) vão como as strings `"inf"`, `"-inf"` e `"nan"`.

Grafo:

```
app ──► io ──► setup ──► mesher ──► geom
 │       │       │          │
 │       └───────┴──────────┴─────► core
 └──► render, setup, mesher, geom, core
```

## Consequências

- O arquivo fica preso aos dados internos do `BeamResult`. Uma mudança
  neles no `core` exige uma versão nova do formato, com conversão das
  antigas (REQ-014-09). O teste com o arquivo de exemplo da versão 1 em
  `tests/data` avisa quando isso acontece.
- O arquivo é maior do que seria só com os valores nodais: cerca de 1 KB
  por barra e por resultado (2 KB na segunda ordem). O NFR-014-02 é medido
  com isso.
- O `io` fica mais alto no grafo. Os leitores e escritores de CAD (020)
  continuam no `io`.

## Alternativas consideradas

- **Recalcular as barras ao abrir**, gravando só os valores nodais.
  - Exige refatorar as três análises do `core` em "resolver" e
    "recuperar".
  - Um resultado desatualizado foi feito sobre um documento e uma malha que
    já mudaram. Recalculá-lo exigiria gravar também uma cópia do modelo
    analisado.
  - Na segunda ordem, a recuperação depende do estado convergido.
- **Refazer a análise ao abrir.** Contradiz a decisão de sempre gravar os
  resultados (014, questão 2), e um resultado desatualizado não pode ser
  refeito.
- **O arquivo de projeto no `setup`.** Mistura o documento com o formato
  de arquivo, e o `setup` não deveria conhecer JSON.
- **Um módulo novo (`project`).** Seria mais um módulo para o que a
  arquitetura já atribui ao `io`.
- **RapidJSON, simdjson ou JSON escrito à mão.** O nlohmann/json já está
  na arquitetura, é MIT e está no vcpkg. Os blobs em base64 tiram dele o
  peso dos números grandes.
