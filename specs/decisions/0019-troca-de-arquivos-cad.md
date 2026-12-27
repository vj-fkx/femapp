# ADR 0019 — Troca de arquivos CAD: STEP e IGES pelo XCAF do OpenCASCADE, DXF próprio

Status: aceita; a decisão 2 (DXF próprio) substituída pela [ADR 0029](0029-retirada-do-dxf.md) · Data: 2026-12-17

## Contexto

A feature 020 importa STEP, IGES e DXF e exporta STEP e DXF, com um
relatório do que entrou, do que foi reparado e do que ficou de fora, e
com as camadas e as cores. O OpenCASCADE (ADR 0001) já é o núcleo B-rep
de `geom` e lê e escreve STEP e IGES, mas não DXF. As bibliotecas C++ de
DXF conhecidas são GPL (libdxfrw, dxflib), o que a constituição proíbe
(§8.3), ou proprietárias (Open Design Alliance). A versão instalada pelo
vcpkg é a 8.0.1, cujos toolkits de troca de dados se chamam `TKDE*`.

## Decisão

1. **STEP e IGES pelo XCAF do OpenCASCADE**, em `geom` (só nos `.cpp`,
   como o resto do OCCT):
   - os leitores `STEPCAFControl_Reader` e `IGESCAFControl_Reader` e o
     escritor `STEPCAFControl_Writer`, com parâmetros por chamada;
   - um documento XCAF por job, para as montagens, os nomes, as cores e
     as camadas;
   - o reparo pelo `ShapeFix` e a costura pelo `BRepBuilderAPI_Sewing`.
   `geom` passa a ligar os toolkits TKDE, TKXSBase, TKDESTEP, TKDEIGES,
   TKXCAF, TKLCAF, TKCAF, TKCDF, TKVCAF, TKV3d e TKService, todos
   dinâmicos.
2. **DXF por leitor e escritor próprios**, em `io`, sem dependência nova:
   o DXF ASCII de R12 a 2018 na leitura e o 2013 na escrita.
3. **Um resultado comum** em `geom` (`CadImport`, `CadReport`), que os
   dois caminhos produzem e um único `importEdit` aplica ao desenho.

## Consequências

- A distribuição leva mais DLLs do OCCT, entre elas o TKV3d e o
  TKService, de que o XCAF depende, mesmo sem usar a visualização do
  OCCT. A 039 (packaging) precisa incluí-las.
- O formato DXF é mantido por nós: cada versão nova do AutoCAD pode pedir
  ajustes. A auditoria do `ezdxf` no CI e um fuzzer do leitor reduzem o
  risco.
- O `io` não usa o OCCT: o DXF chega às curvas e às cotas de `geom` sem
  passar pelo B-rep. As regiões e os sólidos saem no DXF como arestas.
- A troca de STEP e IGES é serializada (um job por vez e um mutex), por
  causa do estado global que ainda resta no OCCT.

## Alternativas consideradas

- libdxfrw, dxflib — GPL, proibidas (constituição §8.3).
- Open Design Alliance (Teigha) — proprietária e paga.
- `STEPControl_Reader` e `IGESControl_Reader` sem XCAF — perdem as cores,
  as camadas, os nomes e a estrutura das montagens.
- O `DE_Wrapper` do OCCT — esconde o percurso e o reparo, de que o
  relatório precisa.
- Um conversor externo (FreeCAD ou ODA File Converter em linha de
  comando) — o produto ficaria dependente de um programa instalado à
  parte (product §5.1: sem ferramentas externas).
