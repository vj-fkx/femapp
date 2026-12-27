# Requisitos — 033 modal-analysis

Status: aprovado · Data: 2026-12-27

O mantenedor pediu em 2026-12-27 a feature inteira sem paradas ("only stop if
you need my input"); as fases foram escritas e seguidas sob esse pedido.

## 1. Contexto e objetivo

As frequências naturais e os modos de vibração de qualquer modelo mecânico do
femapp: treliças, vigas, sólidos 2D e 3D e as suas misturas. Usa as matrizes de
massa da 032 e o caminho que a flambagem já tem na interface (modos, animação,
tabelas, projeto, `.vtu`).

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero as primeiras frequências e os modos do meu
  modelo, animados, para evitar ressonância.
- **US-2** Como engenheiro, quero a massa efetiva de cada modo, para saber
  quantos modos uma análise sísmica ou dinâmica precisa.
- **US-3** Como engenheiro, quero pôr massas pontuais (equipamentos) nos nós.
- **US-4** Como engenheiro, quero guardar e exportar os modos.

## 3. Requisitos funcionais (EARS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-033-01 | QUANDO o usuário pedir a análise modal, o sistema DEVE calcular as n menores frequências naturais (n de 1 a 200; 10 por padrão) de K φ = ω² M φ e os seus modos, com qualquer mistura de barras, sólidos 2D e 3D, molas e bases elásticas. | US-1 |
| REQ-033-02 | O sistema DEVE usar a massa consistente por padrão e a concentrada quando escolhida. | US-1 |
| REQ-033-03 | O sistema DEVE aceitar modelos sem apoios ou com mecanismos: os movimentos de corpo rígido saem com 0 Hz, contados no resultado. | US-1 |
| REQ-033-04 | O sistema NÃO DEVE perder frequências, também as repetidas: com o solver direto, a contagem de Sturm confirma; SE não puder confirmar, ENTÃO DEVE dizê-lo numa nota. | US-1 |
| REQ-033-05 | Cada modo DEVE dar a frequência f (Hz), ω (rad/s), o período, e a forma com a maior translação igual a 1; nas barras, a forma ao longo do vão. | US-1 |
| REQ-033-06 | Cada modo DEVE dar os fatores de participação e a massa efetiva em x, y e z, como fração da massa total, com o acumulado. As direções que o modelo não tem ficam vazias. | US-2 |
| REQ-033-07 | As cargas, a temperatura e os recalques do caso NÃO DEVEM mudar as frequências; os apoios com recalque ficam fixos. Um caso sem cargas DEVE ser aceito. | US-1 |
| REQ-033-08 | O sistema DEVE recusar o modelo sem massa ou com um material sem massa específica (032), com o nome do material. SE houver menos frequências do que as pedidas, ENTÃO DEVE dar as que há, com uma nota. | US-1 |
| REQ-033-09 | O sistema DEVE oferecer massas pontuais em nós (pontos do desenho ou grupos), com a massa e, opcionalmente, as inércias de rotação em x, y e z; entram na massa, na massa total e no peso próprio, e aparecem no desenho com um símbolo. | US-3 |
| REQ-033-10 | A análise DEVE rodar fora da thread da interface, com progresso e cancelamento (011), e usar o solver direto ou o iterativo como a estática (025). | US-1 |
| REQ-033-11 | A interface DEVE oferecer "Modal" no diálogo da análise, com o número de modos e o tipo de massa; rodar todos os casos com o tipo modal DEVE calcular uma vez só. | US-1 |
| REQ-033-12 | A interface DEVE mostrar a tabela dos modos (f, período, ω, massas efetivas e acumuladas), a massa total e o centro de massa, a tabela dos deslocamentos do modo escolhido e o modo animado no viewport. | US-1, 2 |
| REQ-033-13 | O projeto DEVE guardar o tipo de análise, as opções, as massas pontuais e os resultados (versão 14); um projeto da versão 13 DEVE abrir igual. | US-4 |
| REQ-033-14 | A exportação `.vtu` DEVE gravar um arquivo por modo, com a frequência no nome, e o `.pvd`. | US-4 |
| REQ-033-15 | Os textos novos DEVEM passar por `tr()`, com o pt_BR. | US-1 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-033-01 | Benchmarks: NAFEMS FV2, FV4, FV5, FV32 e FV52 com os modos de referência dentro de 2% (malhas registradas), a FV52 com os lados presos por inteiro (w e o deslocamento ao longo do lado), que é a placa espessa das referências; com w = 0 só nas arestas de baixo, como o enunciado, a malha 3D converge para valores 4 a 6% menores, e o teste só os registra (2026-12-27); vigas e placas contra soluções exatas. | Testes de verificação |
| NFR-033-02 | O resíduo relativo de cada modo DEVE ser ≤ 1e-6, os modos ortogonais em M a 1e-8. | Testes |
| NFR-033-03 | 10 modos de um pórtico de 10 mil GDL em até 5 s; de um sólido `Hex8` de ~100 mil GDL em até 5 min; de ~1 milhão de GDL, registrado, com pico < 8 GB. | `bench_modal` em Release |
| NFR-033-04 | O mesmo resultado com 1 ou várias threads, dentro da tolerância. | Teste |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-033-01 a 08, NFR-033-02, 04) Testes de `core`: o
  autovalor contra o denso, repetidas, corpo rígido, massa concentrada, sem
  cargas, recalque, cancelamento, recusas, os dois solvers.
- [ ] **AC-2** (NFR-033-01) Os benchmarks com os números.
- [ ] **AC-3** (REQ-033-09) Testes de `core`, `setup`, `io` e `app` das massas.
- [ ] **AC-4** (REQ-033-10 a 12, 15) Testes de `setup` e `app`.
- [ ] **AC-5** (REQ-033-13, 14) Testes de `io`.
- [ ] **AC-6** (NFR-033-03) O benchmark com os números em `tasks.md`.
- [ ] **AC-7** [M] Roteiro manual: um pórtico com uma massa pontual e uma peça
  3D, os modos animados, salvar, reabrir e abrir o `.vtu` no ParaView.

## 6. Fora de escopo

- Resposta no tempo, espectro sísmico, amortecimento (034).
- Rigidez geométrica: modos de estruturas tracionadas ou comprimidas.
- Tensões modais. Massa distribuída não estrutural (usar a massa específica).

## 7. Questões em aberto

Nenhuma.
