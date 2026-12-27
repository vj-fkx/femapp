# Requisitos — 034 transient-dynamics

Status: aprovado · Data: 2026-12-27

O mantenedor pediu em 2026-12-27 a feature inteira sem paradas ("Start 34
non-stop way"); as fases foram escritas e seguidas sob esse pedido.

## 1. Contexto e objetivo

A resposta no tempo de qualquer modelo mecânico linear: M ü + C u̇ + K u = F(t),
por integração direta (Newmark) ou por superposição dos modos da 033, com
amortecimento, cargas que variam no tempo e aceleração da base.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero aplicar uma carga súbita, um pulso, uma carga
  harmônica ou uma tabela no tempo e ver a resposta da estrutura.
- **US-2** Como engenheiro, quero sacudir a base com um acelerograma.
- **US-3** Como engenheiro, quero ver a resposta animada, as tensões e os
  esforços em cada instante, e o gráfico de um nó no tempo.
- **US-4** Como engenheiro, quero guardar e exportar a resposta.

## 3. Requisitos funcionais (EARS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-034-01 | QUANDO o usuário pedir a análise transiente de um caso ou combinação, o sistema DEVE integrar M ü + C u̇ + K u = F(t) no tempo pedido, com qualquer mistura de barras, sólidos 2D e 3D, molas, bases elásticas e massas pontuais. | US-1 |
| REQ-034-02 | O sistema DEVE oferecer a integração direta de Newmark, com passo constante e β = 1/4, γ = 1/2 por padrão, e DEVE recusar β e γ que não sejam incondicionalmente estáveis (2β ≥ γ ≥ 1/2). | US-1 |
| REQ-034-03 | O sistema DEVE oferecer a superposição modal com os n primeiros modos, integrada exatamente para cargas lineares em cada passo, com a correção estática dos modos deixados de fora quando a estrutura tem apoios. | US-1 |
| REQ-034-04 | O sistema DEVE oferecer: sem amortecimento; Rayleigh C = αM + βK, por α e β ou por duas razões de amortecimento em duas frequências; e, na superposição modal, uma razão igual para todos os modos. | US-1 |
| REQ-034-05 | Cada caso de carga DEVE ter uma função do tempo que multiplica as suas ações: constante, degrau, rampa, pulso retangular, triangular ou de meio seno, harmônica ou tabela. Numa combinação, cada caso segue a sua função, vezes o seu fator. | US-1 |
| REQ-034-06 | O sistema DEVE aceitar uma aceleração da base (um vetor vezes uma função do tempo), igual em todos os apoios; os deslocamentos são relativos à base, e o relatório DEVE dizê-lo. | US-2 |
| REQ-034-07 | O usuário DEVE escolher o início: em repouso sem deslocamento, ou em equilíbrio estático com as cargas de antes do instante zero. SE o modelo não tiver apoios bastantes para o equilíbrio, ENTÃO o sistema DEVE recusá-lo com o nó e a direção do mecanismo. | US-1 |
| REQ-034-08 | Os recalques DEVEM valer desde antes do início, sem oscilar: a solução estática deles se soma à resposta. | US-1 |
| REQ-034-09 | O sistema DEVE guardar os instantes pedidos (um a cada n passos, o primeiro e o último sempre), cada um com deslocamentos, velocidades, acelerações, esforços, tensões e reações; as reações incluem a inércia e o amortecimento. | US-3 |
| REQ-034-10 | O sistema DEVE dar o maior deslocamento de todos os passos, também os não guardados, com o nó, a direção e o instante. | US-3 |
| REQ-034-11 | SE os instantes pedidos forem ocupar mais de 4 GB, ENTÃO o sistema DEVE recusar antes de integrar e dizer de quantos em quantos passos guardar. O sistema DEVE recusar passo, duração, função ou opção inválidos com uma mensagem que diga qual, e o modelo sem massa (032). | US-1 |
| REQ-034-12 | A análise DEVE aceitar modelos sem apoios, em repouso no início. | US-1 |
| REQ-034-13 | A análise DEVE rodar fora da thread da interface, com o progresso por passo e o cancelamento (011), com o solver direto ou o iterativo (025). | US-1 |
| REQ-034-14 | A interface DEVE oferecer "Transient" no diálogo da análise com todas as opções, e a função do tempo na edição do caso de carga, com desfazer; a tabela aceita texto colado. | US-1, 2 |
| REQ-034-15 | A interface DEVE deixar escolher o instante e percorrê-los em animação (tocar e parar); a escala da deformada e a faixa automática de cores DEVEM ser as mesmas em todos os instantes. As tabelas, os diagramas e a consulta mostram o instante escolhido. | US-3 |
| REQ-034-16 | A interface DEVE mostrar o gráfico no tempo do deslocamento, da velocidade, da aceleração ou da reação de um nó escolhido, marcar o instante mostrado e o maior valor, e exportá-lo em CSV. | US-3 |
| REQ-034-17 | O projeto DEVE guardar as funções do tempo, as opções e os resultados (versão 15); um projeto da versão 14 DEVE abrir igual. | US-4 |
| REQ-034-18 | A exportação `.vtu` DEVE gravar um arquivo por instante, com o tempo em segundos no `.pvd` (um `.pvd` por resultado transiente), as velocidades e as acelerações. | US-4 |
| REQ-034-19 | Os textos novos DEVEM passar por `tr()`, com o pt_BR. | US-1 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-034-01 | Contra soluções exatas: 1 GDL (degrau, harmônica, amortecido, base) e uma viga biapoiada com carga súbita dentro de 1%; o erro do Newmark cai com Δt² (ordem ≥ 1,9). | Testes de verificação |
| NFR-034-02 | Sem amortecimento e sem carga, a energia se conserva a 1e-6 em mil passos; com todos os modos, a superposição e o Newmark com passo fino concordam a 1%. | Testes |
| NFR-034-03 | Um pórtico de 10 mil GDL com 1000 passos em até 15 s; um sólido `Hex8` de ~100 mil GDL com 100 passos em até 5 min, pico < 8 GB. | `bench_transient` em Release |
| NFR-034-04 | O mesmo resultado com 1 ou várias threads, dentro da tolerância. | Teste |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-034-01 a 13, NFR-034-02, 04) Testes de `core` e `setup`.
- [x] **AC-2** (NFR-034-01) As verificações com os números.
- [x] **AC-3** (REQ-034-13 a 16, 19) Testes de `app`.
- [x] **AC-4** (REQ-034-17, 18) Testes de `io`.
- [x] **AC-5** (NFR-034-03) O benchmark com os números em `tasks.md`.
- [ ] **AC-6** [M] Roteiro manual: um pórtico com carga súbita e outro sacudido
  pela base, a animação, o gráfico de um nó, salvar, reabrir e o ParaView.

## 6. Fora de escopo

- Não linearidade no tempo; passo variável; Newmark explícito; HHT-α.
- Espectro de resposta; bases com movimentos diferentes; velocidades iniciais.
- Forças de inércia no interior do vão das barras: os esforços são os elásticos
  de cada elemento (refinar a barra).
- Resposta harmônica permanente (domínio da frequência). Cargas móveis.

## 7. Questões em aberto

Nenhuma.
