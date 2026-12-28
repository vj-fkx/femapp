# Requisitos — 035 shell-elements

Status: aprovado · Data: 2026-12-28

O mantenedor pediu em 2026-12-28 a feature inteira sem paradas ("Start 035", em
resposta a fazê-la do mesmo modo que a 034); as fases foram escritas e seguidas
sob esse pedido.

## 1. Contexto e objetivo

Placas e cascas finas e semiespessas: lajes, chapas, reservatórios, coberturas.
As regiões e as superfícies da 027 já dão malhas de `Tri3` e `Quad4` no espaço,
até aqui deixadas de fora da análise. Esta feature lhes dá uma formulação de
casca com 6 GDL por nó, sem travamento, com esforços e tensões nas duas faces.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero dar material e espessura a uma região ou a uma
  superfície e analisá-la como placa ou casca.
- **US-2** Como engenheiro, quero apoiar e carregar as bordas e as faces delas.
- **US-3** Como engenheiro, quero ver N, M e V, e as tensões no topo, no meio e
  na base.
- **US-4** Como engenheiro, quero enrijecer uma casca com vigas.
- **US-5** Como engenheiro, quero guardar e exportar tudo isso.

## 3. Requisitos funcionais (EARS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-035-01 | O sistema DEVE analisar cascas de `Tri3` e `Quad4` em qualquer posição do espaço, com 6 GDL por nó (u, v, w, rx, ry, rz), membrana, flexão e cortante transversal (Reissner-Mindlin, fator 5/6), e quadriláteros empenados. | US-1 |
| REQ-035-02 | As cascas NÃO DEVEM travar por cortante quando a espessura tende a zero, e o giro em torno da normal DEVE ter rigidez que não altere os movimentos de corpo rígido nem os estados de deformação constante. | US-1 |
| REQ-035-03 | O usuário DEVE atribuir a casca a regiões, superfícies, sólidos do tipo superfície, grupos de dimensão 2 e elementos escolhidos: material, espessura, eixo x de referência e inverter a normal. SE um elemento tiver duas atribuições, for quadrático, tiver área nula ou o material ou a espessura forem inválidos, ENTÃO o sistema DEVE recusar com uma mensagem que diga qual. | US-1 |
| REQ-035-04 | O sistema DEVE aceitar em cascas: pressão (positiva contra a normal) e força por área em eixos globais, nas faces; força e momento por comprimento nas bordas, em eixos globais ou locais; peso próprio; variação uniforme de temperatura e gradiente na espessura. | US-2 |
| REQ-035-05 | O sistema DEVE aceitar molas por área em cascas (globais, ou normal e tangencial) e mostrar as suas forças. | US-2 |
| REQ-035-06 | Apoios, recalques, molas, massas e forças nodais DEVEM poder ir às bordas de regiões e de superfícies; a borda de uma superfície é um alvo do desenho, que sobrevive a uma malha nova. SE uma edição da superfície renumerar as bordas, ENTÃO o alvo DEVE ficar perdido, com aviso, e nunca passar a outra borda. | US-2 |
| REQ-035-07 | Vigas e treliças que dividem nós com cascas DEVEM trabalhar com elas, com todos os GDL. SE cascas e elementos 2D ou 3D de elasticidade estiverem ativos no mesmo modelo, ENTÃO o sistema DEVE recusar e dizer que a ligação vem com a 036. | US-4 |
| REQ-035-08 | As cascas DEVEM ter massa consistente e concentrada, com a inércia de rotação, e entrar nas análises modal e transiente. Segunda ordem e flambagem com cascas DEVEM ser recusadas com uma mensagem. | US-1 |
| REQ-035-09 | O resultado DEVE dar por nó de cada elemento Nx, Ny, Nxy, Mx, My, Mxy, Vx e Vy por comprimento, nos eixos locais da casca, e as deformações generalizadas; os eixos locais DEVEM vir do eixo de referência projetado na superfície, iguais para `Tri3` e `Quad4`. | US-3 |
| REQ-035-10 | O usuário DEVE escolher o topo, o meio ou a base para as tensões (Sxx, Syy, Sxy, principais, von Mises, Tresca) e as deformações; o topo é o lado da normal. | US-3 |
| REQ-035-11 | A média nos nós NÃO DEVE misturar atribuições nem elementos cujas normais ou eixos x difiram de mais de 20°. | US-3 |
| REQ-035-12 | A vista DEVE mostrar as cascas deformadas e coloridas por esforço ou tensão, com a legenda, os extremos, a consulta de um ponto e as tabelas; a normal e o eixo x da atribuição escolhida DEVEM ser desenhados. | US-3 |
| REQ-035-13 | As superfícies sem atribuição de casca DEVEM continuar fora da análise, com o aviso da 027; as linhas sem atribuição de barra sobre as bordas de uma superfície ficam fora sem aviso, como nas bordas das regiões. | US-1 |
| REQ-035-14 | O projeto DEVE guardar as atribuições, os alvos, as cargas e os resultados (versão 16); um projeto da versão 15 DEVE abrir igual. | US-5 |
| REQ-035-15 | A exportação `.vtu` DEVE gravar os esforços, e as tensões no topo, no meio e na base. | US-5 |
| REQ-035-16 | Toda edição DEVE poder ser desfeita, e os textos novos DEVEM passar por `tr()`, com o pt_BR. | US-1 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-035-01 | Malhas distorcidas passam nos testes de membrana, flexão e torção constantes a 1e-9 relativo; um elemento livre tem exatamente 6 modos de energia nula, também empenado. | Testes |
| NFR-035-02 | Placas quadradas apoiadas e engastadas, 16×16: flecha a 2% da solução de referência com `Quad4` e 3% com `Tri3`, de t/L = 1/100 a 1/10000, sem variar mais de 1% entre as duas. | Testes |
| NFR-035-03 | Cobertura de Scordelis-Lo, cilindro pinçado com diafragmas, hemisfério com furo e viga torcida (MacNeal-Harder), com 32 divisões: a 3% da referência com `Quad4` e 5% com `Tri3`. | Testes |
| NFR-035-04 | Membrana de Cook com cascas, 16×16: a 2% da referência com `Quad4` e 3% com `Tri3`. Cinco frequências de uma placa apoiada, 32×32, a 2% da exata. | Testes |
| NFR-035-05 | Uma casca de 100 mil GDL em até 15 s, pico < 4 GB. | `bench_shell` em Release |
| NFR-035-06 | O mesmo resultado com 1 ou várias threads. | Teste |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-035-01, 02, 07 a 11, NFR-035-01, 06) Testes de `core`.
- [x] **AC-2** (NFR-035-02 a 04) Os benchmarks com os números em `tasks.md`.
- [x] **AC-3** (REQ-035-03 a 07, 13) Testes de `setup` e `mesher`.
- [x] **AC-4** (REQ-035-10, 12, 16) Testes de `app` e `render`.
- [x] **AC-5** (REQ-035-14, 15) Testes de `io`.
- [x] **AC-6** (NFR-035-05) `bench_shell`, com os números em `tasks.md`.
- [ ] **AC-7** [M] Roteiro manual: uma laje com pressão e bordas apoiadas, uma
  cobertura cilíndrica enrijecida por vigas, os esforços, topo e base, salvar,
  reabrir e o ParaView.

## 6. Fora de escopo

- Cascas quadráticas (`Tri6`, `Quad8`, `Quad9`); compostos e ortotropia.
- Ligação de cascas com sólidos e excentricidade entre viga e casca (036).
- Flambagem e não linearidade de cascas. Armadura de lajes.
- Espessura variável dentro de um elemento; a espessura desenhada em 3D.

## 7. Questões em aberto

Nenhuma.
