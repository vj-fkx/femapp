# ADR 0029 — Retirada da importação e da exportação de DXF

Status: aceita · Data: 2026-12-26

## Contexto

A 020 fez um leitor e um escritor de DXF próprios em `io` (ADR 0019, decisão
2), porque o OpenCASCADE não lê DXF e as bibliotecas conhecidas são GPL ou
proprietárias. São cerca de 2.600 linhas de código e 1.400 de testes, com um
fuzzer e a auditoria do `ezdxf` no CI, e cada versão nova do AutoCAD pode
pedir ajustes. O mantenedor decidiu em 2026-12-26 simplificar o aplicativo.

## Decisão

1. Retirar a importação e a exportação de DXF: o código de `io`, os hooks do
   `app`, os testes, o fuzzer, a auditoria e os passos do CI.
2. Ficam a importação de STEP e IGES e a exportação de STEP, no mesmo
   resultado comum de `geom` (`CadImport`, `CadReport`), sem os campos que só
   o DXF preenchia.
3. Um DXF passa a ser recusado como qualquer arquivo que não é STEP nem IGES.

## Consequências

- Plantas e pórticos em DXF precisam ser convertidos para STEP ou IGES antes
  de importar. Camadas e cores vêm nesses formatos; as cotas não.
- O desenho mantém as convenções do DXF para arcos, elipses e planos (o
  *arbitrary axis*), que não dependem da troca de arquivos.
- O formato do projeto não muda: projetos com geometria vinda de um DXF
  continuam abrindo.
- O código retirado fica no histórico do git, no commit anterior a esta
  mudança, se a troca com o AutoCAD voltar ao escopo.

## Alternativas consideradas

- Manter só a importação — ficaria a parte maior e mais exposta a arquivos
  ruins (o leitor e o fuzzer).
- Esconder o DXF da interface e manter o código — não simplifica nada.
