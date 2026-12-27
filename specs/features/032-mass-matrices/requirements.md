# Requisitos — 032 mass-matrices

Status: aprovado · Data: 2026-12-26

O mantenedor pediu em 2026-12-26 a feature inteira sem paradas ("only stop if
you need my input"); as três fases foram escritas e seguidas sob esse pedido.

## 1. Contexto e objetivo

A análise modal (033) e a dinâmica (034) resolvem com a matriz de massa **M**,
que o femapp ainda não tem. Esta feature dá a massa **consistente** e a
**concentrada** de todos os elementos estruturais do `core`: treliças, vigas
(retas, em arco, isoparamétricas, com empenamento) e sólidos 2D e 3D, lineares
e quadráticos. Não há mudança na interface: ela aparece para o usuário na 033.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero que as frequências (033) venham de uma massa
  correta para cada elemento, com as mesmas hipóteses da rigidez.
- **US-2** Como engenheiro, quero escolher massa consistente ou concentrada,
  para comparar com outros programas.
- **US-3** Como engenheiro, quero saber a massa total e o centro de massa do
  modelo, para conferi-lo antes de analisar.

## 3. Requisitos funcionais (EARS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-032-01 | O sistema DEVE calcular a massa consistente ∫ρ NᵀN dV de `Tri3`, `Quad4`, `Tri6`, `Quad8` e `Quad9` nos estados planos (vezes a espessura no de tensão, por unidade de espessura no de deformação) e axissimétrico (a volta inteira, como a rigidez). | US-1 |
| REQ-032-02 | O mesmo para `Tet4`, `Pyramid5`, `Wedge6`, `Hex8`, `Tet10`, `Pyramid13`, `Pyramid14`, `Wedge15`, `Wedge18`, `Hex20` e `Hex27`. A massa NÃO DEVE depender da formulação (modos incompatíveis) nem da integração reduzida. | US-1 |
| REQ-032-03 | A massa da treliça DEVE atuar em todas as direções (axial e transversais), em 2D e 3D. | US-1 |
| REQ-032-04 | A massa consistente das vigas DEVE usar o campo de deslocamentos da própria rigidez (Euler-Bernoulli, Timoshenko, arco exato, isoparamétrica), com a inércia de translação da seção, a de torção em torno do centroide e, com empenamento, a de ρIw. | US-1 |
| REQ-032-05 | A inércia rotatória de flexão (ρIy, ρIz) DEVE entrar na teoria de Timoshenko e NÃO na de Euler-Bernoulli. | US-1 |
| REQ-032-06 | As liberações, as molas de extremidade, as excentricidades rígidas e as condições de empenamento DEVEM ser condensadas na massa com a mesma transformação da rigidez. As excentricidades não têm massa própria. | US-1 |
| REQ-032-07 | A massa concentrada DEVE conservar a massa total em cada direção, não ter termos entre nós diferentes e ser definida positiva nos GDL dos seus elementos; nos sólidos DEVE ser diagonal. | US-2 |
| REQ-032-08 | O sistema DEVE montar **M** nos GDL livres com o mesmo `DofMap` da rigidez, em paralelo, com o cancelamento e o progresso da 011. | US-1 |
| REQ-032-09 | SE o material de um elemento que participa da análise não tiver a massa específica, ou se a massa total for zero, ENTÃO o sistema DEVE recusar com o nome do material. ρ = 0 dado explicitamente DEVE ser aceito (elemento sem massa). | US-1 |
| REQ-032-10 | O sistema DEVE dar a massa total e o centro de massa do modelo. | US-3 |
| REQ-032-11 | A massa NÃO DEVE depender das cargas nem do estado de referência da segunda ordem. | US-1 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-032-01 | Movimento rígido: para uma translação unitária t, tᵀMt = massa total, a 1e-12 relativo, nas duas massas (menos a consistente das vigas sobre fundação elástica, cujo campo não é rígido); para uma rotação rígida, a consistente dá o momento de inércia exato em elementos de lados retos, a 1e-10. | Testes por elemento |
| NFR-032-02 | Frequências contra as soluções exatas: barra axial, eixo em torção, viga biapoiada e em balanço (Euler-Bernoulli e Timoshenko). A massa consistente DEVE convergir por cima, na ordem do elemento em ω²: 2 nos lineares e na viga de Timoshenko reta ou em arco, 4 nos quadráticos, na viga cúbica de Euler-Bernoulli e na isoparamétrica (corrigido em 2026-12-26 pelo que foi medido); a concentrada DEVE convergir. | Testes com autovalores densos |
| NFR-032-03 | Montar M de um modelo de ~1 milhão de GDL em `Hex8` DEVE levar no máximo o tempo da montagem de K. | `bench_mass` em Release |
| NFR-032-04 | O resultado DEVE ser o mesmo com 1 ou várias threads. | Teste |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-032-01, 02, NFR-032-01) Testes por tipo de sólido:
  simetria, definição positiva, massa total, inércia de rotação, axissimétrico.
- [ ] **AC-2** (REQ-032-03 a 06, 11, NFR-032-01) Testes de barras: matrizes
  conhecidas, liberações, molas, excentricidades, arco, isoparamétrica,
  empenamento.
- [ ] **AC-3** (REQ-032-07) Testes da concentrada para todos os elementos.
- [ ] **AC-4** (REQ-032-08 a 10, NFR-032-04) Testes da montagem, das recusas,
  da massa total e do centro de massa; uma ou várias threads.
- [ ] **AC-5** (NFR-032-02) As frequências contra as soluções exatas.
- [ ] **AC-6** (NFR-032-03) O benchmark com o número em `tasks.md`.

## 6. Fora de escopo

- A análise modal e a sua interface, com a escolha da massa (033).
- Massas pontuais e massa não estrutural dadas pelo usuário: propostas para a
  033, com a interface e o arquivo de projeto.
- Amortecimento (034), massa de cascas (035).

## 7. Questões em aberto

Nenhuma.
