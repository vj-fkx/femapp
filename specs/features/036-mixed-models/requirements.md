# Requisitos — 036 mixed-models

Status: aprovado · Data: 2026-12-28

O mantenedor pediu em 2026-12-28 a feature inteira sem paradas ("Start 36
effective immediately", em resposta a fazê-la do mesmo modo que a 035).

## 1. Contexto e objetivo

Barras, cascas e sólidos no mesmo modelo: um pilar de barra sobre um bloco de
sólido, uma parede de casca engastada numa base, uma laje com vigas embaixo. Os
sólidos só têm translações: sem uma ligação, a barra ou a casca que os toca gira
livre, ou nem divide nós com eles, porque o gerador de malha não os une.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero ligar barras e cascas aos sólidos que tocam,
  sem casar as malhas.
- **US-2** Como engenheiro, quero escolher entre uma ligação rígida e uma rótula.
- **US-3** Como engenheiro, quero a viga abaixo ou acima da casca que enrijece.
- **US-4** Como engenheiro, quero guardar, reabrir e desfazer tudo isso.

## 3. Requisitos funcionais (EARS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-036-01 | O sistema DEVE analisar barras, cascas e elementos 3D ativos no mesmo modelo, na estática linear, na modal e na transiente. | US-1 |
| REQ-036-02 | O usuário DEVE poder criar uma ligação com os sólidos, para pontos, linhas, regiões, superfícies, bordas, grupos e nós escolhidos, ou para todas as barras e cascas. Os nós das barras e cascas do alvo que estão sobre um elemento 3D ou dentro dele DEVEM segui-lo, com ou sem nós em comum. | US-1 |
| REQ-036-03 | Numa ligação rígida, as translações e os giros do nó DEVEM ser os do sólido na área da seção da barra, ou na espessura da casca; numa rótula, só as translações. A escolha DEVE ser exata para movimentos de corpo rígido e campos lineares, e as forças passadas DEVEM estar em equilíbrio. | US-1, US-2 |
| REQ-036-04 | SE nenhum nó do alvo tocar um elemento 3D ativo, ENTÃO o sistema DEVE recusar e dizer a menor distância. O usuário DEVE poder dar um alcance maior que o automático. | US-1 |
| REQ-036-05 | Forças, massas e molas num nó ligado DEVEM valer. SE um apoio atuar num GDL ligado, ENTÃO o apoio DEVE prevalecer nesse GDL, com aviso. | US-1 |
| REQ-036-06 | SE uma viga ou casca dividir nós com elementos 3D sem ligação, ENTÃO o sistema DEVE avisar que ela gira livre ali. Isto substitui a recusa de REQ-025-15 e a de REQ-035-07 para sólidos. | US-2 |
| REQ-036-07 | O usuário DEVE poder afastar uma viga da casca ao longo da normal da casca, somado aos afastamentos globais que já existem. SE um nó da viga não estiver numa casca, ENTÃO o sistema DEVE recusar. | US-3 |
| REQ-036-08 | Elementos 2D de elasticidade com cascas DEVEM continuar recusados, com uma mensagem que diga o que fazer. | US-1 |
| REQ-036-09 | O projeto DEVE guardar as ligações e o afastamento (versão 17); um projeto da versão 16 DEVE abrir igual. | US-4 |
| REQ-036-10 | A ligação DEVE aparecer na árvore, poder ser editada, apagada e desfeita, seguir as entidades numa edição do desenho e ser desenhada na vista; os textos novos DEVEM passar por `tr()`, com o pt_BR. | US-4 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-036-01 | Um corpo livre misto tem exatamente 6 modos de energia nula; reações e cargas em equilíbrio a 1e-9 relativo. | Testes |
| NFR-036-02 | Um balanço metade sólido e metade viga, e metade sólido e metade casca: flecha na ponta a 2% da solução de viga, com malhas que não casam. | Testes |
| NFR-036-03 | Viga T (casca com nervura afastada): flecha a 2% da seção composta, com 20 divisões. | Testes |
| NFR-036-04 | O mesmo resultado com 1 ou várias threads. | Teste |
| NFR-036-05 | Um modelo misto de 100 mil GDL, com o solver direto, em até 150 s, pico < 6 GB (eram 60 s; o mantenedor aceitou o tempo do direto em 2026-12-28). | `bench_mixed` em Release |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-036-01 a 08, NFR-036-01 a 04) Testes de `core`.
- [ ] **AC-2** (REQ-036-02, 04, 07) Testes de `setup`, do desenho ao resultado.
- [ ] **AC-3** (REQ-036-09) Testes de `io`.
- [ ] **AC-4** (REQ-036-10) Testes de `app`.
- [ ] **AC-5** (NFR-036-05) `bench_mixed`, com os números em `tasks.md`.
- [ ] **AC-6** [M] Roteiro manual: um pilar de barra e uma parede de casca sobre
  um bloco, uma laje com vigas afastadas, salvar, reabrir e o ParaView.

## 6. Fora de escopo

- Ligação com giro entre barras e elementos 2D de elasticidade (seguem unidos só
  pelas translações); contato e atrito; ligações flexíveis com rigidez dada.
- Segunda ordem e flambagem de modelos com sólidos ou cascas.
- Ligação de sólidos com malhas que não casam entre si.

## 7. Questões em aberto

Nenhuma.
