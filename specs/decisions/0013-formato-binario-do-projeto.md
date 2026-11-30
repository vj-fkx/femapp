# ADR 0013 — O arquivo de projeto em binário próprio, com o JSON como formato de texto

Status: aceita · Data: 2026-11-30

## Contexto

A ADR 0012 definiu o `.femapp` como um JSON único, com os arrays grandes em
blobs base64. Na T08 da 014, o pórtico do NFR-014-02 (186 705 elementos,
com o resultado da combinação) ficou com 325 MB e levou 3,2 s para salvar e
3,8 s para abrir, contra o limite de 2 s.

A maior parte do tempo foi do nlohmann/json tratando o texto:

- montar a árvore, 1,15 s;
- gerar o texto, 1,25 s;
- analisar o texto, 2,0 s.

O base64 em si custou 0,9 s para codificar e 0,7 s para decodificar. Os
números de tamanho fixo das barras ocupam 230 MB.

O mantenedor quer o binário como formato padrão, e um texto legível que
também possa ser aberto, para ler, comparar versões no git e corrigir à mão
(REQ-014-04, 19, 20).

## Decisão

- **Uma árvore, dois formatos.** O codec das T04 a T07 continua
  convertendo o projeto numa árvore `nlohmann::json` em memória. Os blobs
  passam a ser nós `binary_t`, com o tipo do elemento no `subtype` e os
  bytes em little-endian, em vez de objetos com base64.
- **Binário próprio (`.femapp`, o padrão)**, escrito à mão no `io`:
  - o cabeçalho: uma assinatura de 8 bytes (`89 'FEMAPP' 1A`), a
    `formatVersion`, os tamanhos, a versão do femapp e os CRC32;
  - a árvore em pré-ordem, com etiquetas de 1 byte;
  - os blobs contíguos num bloco final, alinhados a 8 bytes;
  - um CRC32 (o polinômio do zlib) em cada parte, para detectar truncamento
    e corrupção.

  O layout está no design da 014, §5.1.2.
- **Texto (`.femapp.json`):** a mesma árvore em JSON indentado, com os
  blobs como arrays de números, escrito em fluxo. A leitura usa o `parse`
  do nlohmann, e o leitor de blobs aceita os dois tipos de nó.
- **Uma só `formatVersion`** para os dois formatos. O formato do arquivo é
  reconhecido pelo conteúdo, não pela extensão.
- **O base64** fica só para o VTU, que o exige (`format="binary"`).

## Consequências

- **Fica mais fácil:**
  - o NFR-014-02: os blocos vão do e para o arquivo por cópia, sem texto
    nem codificação;
  - o binário fica menor, com cerca de 245 MB no pórtico em vez de 325 MB;
  - o texto pode ser lido e comparado, e não tem limite de tempo.
- **Fica mais difícil:**
  - o binário não se lê num editor; para isso existe o texto;
  - há dois caminhos de escrita e de leitura a manter. A árvore comum e os
    testes de conversão de um formato ao outro e de volta, que deve dar o
    mesmo arquivo (AC-12), garantem que contêm o mesmo;
  - o layout binário é nosso: os 16 primeiros bytes e o CRC no fim do
    cabeçalho ficam fixos em todas as versões, para que uma versão nova
    seja reconhecida.
- **O que continua da ADR 0012:** o `io` sobre `geom`, `mesher` e `setup`;
  o nlohmann/json, agora para a árvore e o texto; o `BeamResult` gravado
  inteiro; e as enumerações por nome.

## Alternativas consideradas

- **Manter o JSON e tirar os blobs de dentro do nlohmann** (a mitigação do
  design §10): deixava o formato igual, mas com um arquivo 30 % maior e
  ainda texto. O mantenedor preferiu o binário.
- **Trocar o nlohmann por uma biblioteca JSON mais rápida** (yyjson,
  simdjson, glaze ou RapidJSON) — uma dependência nova, e o base64 ainda
  custaria cerca de 1,5 s por ida e volta.
- **SQLite** (domínio público): permitiria salvar só o que mudou e ler
  resultados sob demanda. É uma dependência nova e um esquema de tabelas
  para manter, e nada disso é preciso hoje.
- **Contêiner zip ou no estilo `.glb`** (JSON mais blocos binários): é
  rápido, mas mistura texto e binário num arquivo só. O mantenedor
  escolheu o binário puro.
- **CBOR, MessagePack ou BJData do próprio nlohmann** — formatos genéricos,
  sem cabeçalho com as versões, sem CRC e sem blocos alinhados; o CBOR
  grava os números em big-endian.
- **FlatBuffers, Cap'n Proto ou Protocol Buffers** — dependências com
  geração de código a partir de um esquema, para uma árvore que já temos.
