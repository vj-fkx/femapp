# Requisitos — 013 frame-postprocessing

Status: rascunho · Data: 2026-11-27

## 1. Contexto e objetivo

A 012 desenha os resultados das barras no viewport: a deformada e as cores
de deslocamentos e esforços ao longo de cada barra. Ainda faltam as duas
vistas que um engenheiro de estruturas espera de um programa de pórticos:

- **os diagramas de esforços** (normal, cortantes, torçor e fletores),
  desenhados sobre as barras no plano local certo, com os valores nas
  pontas e no extremo de cada barra (REQ-G-19);
- **a seção extrudada:** cada barra desenhada com a forma real da sua
  seção, girada pelos eixos locais. Ela serve para conferir a orientação
  das barras no modelo e para ver o resultado deformado e colorido.

As tensões na seção ficam para uma feature própria.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero ver o diagrama de um esforço (N, Vy, Vz,
  T, My ou Mz) sobre todas as barras, para entender como a estrutura
  trabalha e achar as seções críticas.
- **US-2** Como engenheiro, quero ler o valor de cada esforço nas pontas e
  no ponto máximo de cada barra, com a posição exata do máximo, para
  dimensionar sem procurar nas tabelas.
- **US-3** Como engenheiro, quero ver as barras com a forma real da seção,
  girada pelos eixos locais, para conferir se cada perfil está na posição
  certa antes de analisar.
- **US-4** Como engenheiro, quero ver a seção extrudada também no
  resultado, deformada e colorida, para apresentar o comportamento da
  estrutura.
- **US-5** Como usuário, quero que os diagramas e as seções continuem
  fluidos em modelos grandes.

## 3. Requisitos funcionais (EARS)

### Diagramas de esforços

| ID | Requisito | História |
|----|-----------|----------|
| REQ-013-01 | O sistema DEVE oferecer, na barra de opções do dock Results, o diagrama de um esforço de cada vez: N, Vy, Vz, T, My ou Mz, ou nenhum. O diagrama vale para os resultados estáticos e de segunda ordem; num modo de flambagem fica indisponível. Ele é independente do mapa de cores da 012, e os dois podem aparecer juntos. | US-1 |
| REQ-013-02 | O sistema DEVE desenhar o diagrama de cada barra no seu plano local, sobre a forma original: <br>• Vy e Mz no plano x-y local, com as ordenadas ao longo de y; <br>• Vz e My no plano x-z local, ao longo de z; <br>• N e T no plano x-y local. <br>Os momentos ficam do lado tracionado (Mz > 0 para −y, My > 0 para +z, pela convenção do `core`, REQ-008-21); os demais esforços positivos ficam no sentido positivo do eixo local. Nas barras curvas, o plano acompanha os eixos locais ao longo da barra. | US-1 |
| REQ-013-03 | A forma do diagrama DEVE seguir os valores do `core` nas estações da 012 (REQ-012-05), incluindo o salto numa carga concentrada no vão (as ordenadas dos dois lados no mesmo ponto) e os pontos de extremo do REQ-013-05. | US-1, US-2 |
| REQ-013-04 | A escala das ordenadas DEVE ser automática, com o maior valor absoluto do esforço no resultado valendo uma fração fixa da maior dimensão da estrutura. O usuário DEVE poder trocar o fator da escala. Trocar o fator NÃO DEVE refazer a geometria. | US-1, US-5 |
| REQ-013-05 | O sistema DEVE mostrar como texto, com a unidade do documento e o formato da 012 (REQ-012-19): <br>• o valor do esforço nas duas pontas de cada barra; <br>• o valor e a posição x do extremo dentro da barra, quando ele não está numa ponta. <br>O extremo DEVE ser o do `core`, na posição exata (onde a derivada do esforço muda de sinal), e não só o maior entre as amostras. Um rótulo que cobriria outro ou ficaria sobre uma barra muito pequena na tela não aparece. Os rótulos podem ser desligados. | US-2 |
| REQ-013-06 | O diagrama DEVE ser preenchido em cor translúcida, com uma cor para os valores positivos e outra para os negativos, e o contorno das ordenadas em traço contínuo. | US-1 |

### Seção extrudada

| ID | Requisito | História |
|----|-----------|----------|
| REQ-013-07 | O sistema DEVE oferecer, no menu View, a exibição das barras com a seção extrudada, ligada e desligada, no modelo e na exibição de resultados. | US-3, US-4 |
| REQ-013-08 | A seção extrudada DEVE usar o contorno real da seção atribuída (retângulo, círculo, tubos, perfis I, U, T e cantoneira, paredes finas e polígono com furos), centrado no eixo da barra e girado pelos eixos principais locais. Ela DEVE seguir o comprimento flexível, curvo nas barras curvas, e as ligações rígidas DEVEM aparecer como linhas finas. Uma seção genérica, sem forma, aparece como um quadrado da mesma área, em cor própria. As treliças também aparecem. | US-3 |
| REQ-013-09 | ENQUANTO a exibição de resultados estiver ligada, a seção extrudada DEVE seguir a deformada (cada estação deslocada e girada pela escala vezes o deslocamento e a rotação) e as cores da grandeza escolhida na 012. Trocar a escala, a grandeza ou as faixas NÃO DEVE refazer a geometria. | US-4, US-5 |
| REQ-013-10 | SE a seção extrudada do modelo passar de um orçamento de triângulos, ENTÃO o sistema DEVE simplificar os contornos (menos pontos nas curvas) e, se ainda não couber, desenhar as barras como linhas, avisando na barra de status. | US-5 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-013-01 | Os diagramas do pórtico do `bench_line_mesh` (cerca de 10⁵ barras), Release, máquina do mantenedor, DEVEM ser preparados fora da thread da interface, sem bloqueá-la mais que 100 ms seguidos, em ≤ 2 s, e manter ≥ 30 FPS ao orbitar. | Benchmark como o `bench_result_view` (012) e roteiro manual |
| NFR-013-02 | A seção extrudada DEVE manter ≥ 30 FPS com 10⁴ barras de perfil I, deformada e colorida, nas mesmas condições. | Roteiro manual com o contador de FPS |
| NFR-013-03 | A geometria dos diagramas, dos contornos e da extrusão, os extremos e as posições dos rótulos DEVEM ser testados sem GPU; a parte de GPU, com o backend `Null`. | Testes unitários e de fumaça no CI |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-013-02, 03, 05) Viga biapoiada com carga uniforme q,
  diagrama de Mz:
  - as ordenadas nas estações são os valores do `core` vezes a escala, do
    lado −y local (tracionado);
  - o rótulo do extremo é qL²/8 em 1e−9, em x = L/2 em 1e−6·L;
  - as pontas valem 0.
- [ ] **AC-2** (REQ-013-03, 05) Viga com carga concentrada a 0,3 L:
  - o diagrama de Vy salta na carga, com as duas ordenadas no mesmo ponto;
  - o extremo de Mz fica na carga.
- [ ] **AC-3** (REQ-013-05) Viga engastada e apoiada com carga uniforme: o
  momento positivo máximo é 9qL²/128 em x = 5L/8 do engaste (1e−9 no
  valor, 1e−6·L na posição), achado entre as amostras.
- [ ] **AC-4** (REQ-013-02) Num pórtico 3D com barras de ângulo de rotação
  30°, o diagrama de My fica no plano x-z local e o de Mz no x-y, girados
  com a barra; numa barra curva, o plano acompanha os eixos ao longo dela.
- [ ] **AC-5** (REQ-013-08) Os contornos extrudados:
  - um retângulo b × h girado 30° tem os vértices nas posições esperadas
    em 1e−12;
  - os perfis I, tubo e polígono com furo têm os contornos da seção;
  - uma barra curva segue o arco;
  - uma seção genérica vira o quadrado de mesma área.
- [ ] **AC-6** (REQ-013-04, 09) Trocar a escala do diagrama, a escala da
  deformada, a grandeza ou as faixas não refaz a geometria; a seção
  deformada desloca e gira as estações como o `core`.
- [ ] **AC-7** (REQ-013-10) Com um orçamento pequeno, os contornos são
  simplificados e, abaixo dele, as barras viram linhas, com o aviso.
- [ ] **AC-8** (REQ-013-01, 06, 07, NFR-013-01, 02, roteiro manual): os
  seis diagramas no pórtico 2×2 e num pórtico 3D; os rótulos; a seção
  extrudada no modelo e no resultado; 30 FPS nos modelos grandes.
- [ ] **AC-9** (NFR-013-01, 03) O benchmark dos diagramas, os testes sem
  GPU, o teste de fumaça com o backend `Null` e o CI verde nas quatro
  plataformas.

## 6. Fora de escopo

- Tensões na seção (normal, cisalhamento, von Mises) e as do empenamento:
  feature própria.
- Diagramas de modos de flambagem, de envoltórias e de várias combinações
  ao mesmo tempo.
- Diagramas sobre a forma deformada.
- Diagramas e seções de cascas e sólidos.
- Seleção e clique sobre a superfície da seção extrudada (a seleção
  continua pelas linhas das barras).
- Exportar imagem ou relatório dos diagramas (014).
- Tradução pt_BR dos textos novos (pendência do roadmap, como da 009 à
  012).

## 7. Requisitos globais relacionados

REQ-G-19 (diagramas de esforços em barras), REQ-G-17 e REQ-G-18 (cores e
deformada sobre a seção extrudada), REQ-G-20 (≥ 30 FPS), constituição §3
(GPU pela Qt RHI) e §5.2 (unidades sempre exibidas).

## 8. Questões em aberto

- [x] Diagramas: os seis, um por vez (decidido em 2026-11-27).
- [x] Valores: nas pontas e no extremo exato de cada barra (decidido em
  2026-11-27).
- [x] Seção extrudada: forma real, no modelo e no resultado, deformada e
  colorida (decidido em 2026-11-27).
- [x] Tensões: ficam para uma feature própria (decidido em 2026-11-27).
- [ ] A fração da escala automática dos diagramas (proposta: 8% da maior
  dimensão, um pouco menos que a deformada, para os dois juntos não se
  confundirem) e o orçamento de triângulos da seção extrudada (proposta:
  4·10⁶ triângulos).
