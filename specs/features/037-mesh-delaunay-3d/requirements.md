# Requisitos — 037 mesh-delaunay-3d

Status: aprovado · Data: 2026-12-29

O mantenedor pediu em 2026-12-29 a feature inteira sem paradas ("Let's go full
throttle on 37"), do mesmo modo que a 035 e a 036.

## 1. Contexto e objetivo

A varredura (026) só malha extrusões e revoluções; as outras peças ficam de fora.
Esta feature enche qualquer sólido válido de tetraedros, com a borda dada pela
malha de superfície da 027, sem mudar essa borda.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero malhar qualquer sólido desenhado ou importado.
- **US-2** Como engenheiro, quero um conjunto de peças com os mesmos nós onde
  elas se tocam, misturando varredura e tetraedros.
- **US-3** Como engenheiro, quero tetraedros de bom formato, no tamanho que eu
  escolher, mais finos onde a peça curva.
- **US-4** Como engenheiro, quero carregar, apoiar, calcular, salvar e reabrir
  esses sólidos como os varridos.

## 3. Requisitos funcionais (EARS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-037-01 | As opções de malha de um sólido DEVEM ter o tipo **Tetrahedra**, no `MESHSOLID` e no painel; o MESH DEVE enchê-lo de `Tet4`. | US-1 |
| REQ-037-02 | SE um sólido do tipo Sweep não puder ser varrido, e o usuário não tiver escolhido um modo de varredura, ENTÃO o MESH DEVE malhá-lo com tetraedros e dizê-lo no relatório. Isto muda o REQ-026-04, que o deixava de fora. | US-1 |
| REQ-037-03 | A borda da malha DEVE ser exatamente a malha de superfície das faces do sólido (027), sem nós a mais, com os vazios internos respeitados. | US-1, US-2 |
| REQ-037-04 | Dois sólidos de tetraedros com uma face inteira em comum, ou um deles e uma superfície sobre a face, DEVEM partilhar os nós e os triângulos dela. | US-2 |
| REQ-037-05 | QUANDO uma face inteira for comum a um sólido varrido, os tetraedros DEVEM usar os nós dela, com uma pirâmide (`Pyramid5`) sobre cada quadrilátero. | US-2 |
| REQ-037-06 | As barras sobre uma aresta ou face do sólido DEVEM partilhar os nós (como no REQ-027-23); as que só o tocam ou atravessam DEVEM ser avisadas, para o comando de ligação (036). | US-2 |
| REQ-037-07 | O tamanho DEVE ir do da borda ao do sólido, crescendo no máximo 0,3 por unidade de distância. | US-3 |
| REQ-037-08 | Todo elemento DEVE ter volume positivo, verificado por predicado exato. | US-3 |
| REQ-037-09 | SE a pele se cruzar a si mesma na malha (parede fina demais para o tamanho), ENTÃO o sistema DEVE tentar de novo mais fino; SE ainda falhar, DEVE deixar o sólido de fora, malhar os demais e dizer o motivo (REQ-G-10). | US-1 |
| REQ-037-10 | As cargas, molas e apoios por face, os materiais, a análise e os resultados DEVEM valer como nos sólidos varridos. | US-4 |
| REQ-037-11 | Com a ordem quadrática, os `Tet10` e `Pyramid13`/`Pyramid14` DEVEM ter os nós de meio sobre a geometria (029). | US-3 |
| REQ-037-12 | O projeto DEVE guardar o tipo Tetrahedra (versão 18); um projeto da versão 17 DEVE abrir igual. | US-4 |
| REQ-037-13 | O MESH DEVE mostrar a etapa e o progresso e aceitar o Esc; o relatório DEVE dizer, por sólido, os elementos por tipo e a pior qualidade. Os textos novos DEVEM passar por `tr()`, com o pt_BR. | US-1 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-037-01 | O mesmo resultado com qualquer número de threads. | Teste |
| NFR-037-02 | Nas peças de teste (diedros ≥ 30° e paredes de pelo menos um elemento), nenhum diedro abaixo de 5° e 99% dos elementos com jacobiano escalado ≥ 0,2. | Teste |
| NFR-037-03 | O volume da malha igual ao que a pele encerra, a 1e-9 relativo. | Teste |
| NFR-037-04 | Um sólido com 1 milhão de `Tet4` em até 90 s, pico < 4 GB. | `bench_tetra` em Release |
| NFR-037-05 | Cancelar em até 0,5 s. | Teste |
| NFR-037-06 | Patch test exato numa malha gerada com tetraedros e pirâmides, e a convergência para uma solução conhecida. | Testes |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-037-03, 05, 07, 08, NFR-01 a 03, 05) Testes do gerador.
- [x] **AC-2** (REQ-037-02, 04, 06, 09, 11) Testes do `meshDrawing`.
- [x] **AC-3** (REQ-037-10, NFR-06) Testes de `setup`, do desenho ao resultado.
- [x] **AC-4** (REQ-037-01, 12, 13) Testes de `geom`, `io` e `app`.
- [x] **AC-5** (NFR-037-04) `bench_tetra`, com os números em `tasks.md`.
- [ ] **AC-6** [M] Roteiro manual: uma peça de um STEP que não se varre, com
  apoio e pressão nas faces, encostada num bloco varrido; calcular, salvar e
  reabrir.

## 6. Fora de escopo

- Várias threads dentro de um sólido só (038).
- Contato parcial entre faces: avisado, sem ligação.
- Tamanho pela distância entre faces opostas; camadas junto à parede.
- Bordas presas a malhas importadas.

## 7. Questões em aberto

Nenhuma.
