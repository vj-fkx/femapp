# Roadmap de Features — femapp

Cada linha vira uma pasta `specs/features/NNN-nome/` quando sua especificação começar.

Status: `planejada` → `requisitos` → `design` → `tarefas` → `implementando` → `concluída` (ou `adiada`, parada numa fase por decisão do mantenedor)

O escopo da 1.0 é amplo, então a entrega é em versões intermediárias, cada uma
utilizável de ponta a ponta. Barras e vigas são os primeiros elementos; os
demais vêm depois da geometria completa.

## v0.1 — Fundação

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 001 | project-skeleton | CMake, presets, vcpkg, módulos vazios, janela Qt mínima, CI nas 3 plataformas, clang-format/tidy, verificação do OpenCASCADE | — | concluída |
| 002 | gpu-viewport | `QRhiWidget`, câmera órbita/pan/zoom, eixos, grade | 001 | concluída |
| 003 | mesh-model | `core::Mesh` (todas as topologias, linear e quadrática), grupos, leitor `.msh` | 001 | concluída |
| 004 | mesh-rendering | Malha no viewport: linhas, faces, arestas, casca externa 3D, seleção de elementos, faces, arestas e nós, exibição de nós | 002, 003 | concluída |

## v0.2 — Barras e vigas

Primeira versão que analisa: desenhar um pórtico com linhas, atribuir seções e
cargas, resolver e ver diagramas de esforços.

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 005 | drafting-basics | Módulo `geom`: ponto, linha, polilinha (2D e 3D); linha de comando com coordenadas absolutas/relativas/polares; snaps de extremidade, meio e interseção; grade e ortogonal; mover, copiar, apagar | 002 | concluída |
| 006 | fem-kernel | Funções de forma, quadratura, `DofMap` com GDL por nó, montagem paralela, solver direto | 003 | concluída |
| 007 | truss-elements | Treliça 2D/3D, verificação analítica; `Material`, seção e `Model` em `core` | 006 | concluída |
| 008 | beam-elements | Viga reta Euler-Bernoulli e Timoshenko 2D/3D; seções simétricas e assimétricas; orientação; liberações, molas de ligação e excentricidades; base elástica; cargas no vão; tensões na seção | 007 | concluída |
| 008b | beam-warping-curved | Viga curva `Line3` com curvatura em qualquer direção; seções de paredes finas e poligonal com propriedades numéricas (o empenamento foi adiado para a 008d) | 008 | concluída |
| 008c | beam-second-order | Estática de segunda ordem (P-Δ e P-δ exato na barra, iterativa) e flambagem linear de treliças e vigas retas e curvas | 008b | concluída |
| 009 | line-meshing | Divisão de linhas em elementos (contagem, tamanho, graduação; Line2 ou Line3), nós coincidentes fundidos, divisão em nós em T e cruzamentos, grupos por entidade; comando MESH | 005, 003 | implementando |
| 010 | model-setup-ui | Árvore do modelo, propriedades, materiais, seções, apoios, cargas nodais e distribuídas, undo/redo | 004, 005, 008 | implementando |
| 011 | analysis-runner | Execução assíncrona, progresso, cancelamento, validação do modelo | 008, 010 | implementando |
| 012 | results-visualization | Deformada com escala, mapa de cores, legenda, consulta de valores, reações de apoio | 004, 011 | implementando |
| 013 | frame-postprocessing | Diagramas N/V/M, seção extrudada no viewport | 012 | implementando |
| 014 | project-files | Salvar/abrir projeto `.femapp`, exportar `.vtu`; medir o NFR-005-02 (FPS com 100 mil trechos e a malha de 1 milhão de Tet4) | 010, 012 | implementando |

## v0.3 — Geometria CAD completa e importação

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 015 | curve-kernel | Biblioteca própria de curvas em `geom` (curva paramétrica, ponto mais próximo, interseção, comprimento, divisão, aproximação, índice espacial); snaps, malha, tela e seleção pelas curvas. O OpenCASCADE fica com sólidos e STEP/IGES (019, 020) | 005, 009 | concluída |
| 016 | drafting-entities | Círculo, arco, elipse, retângulo, polígono, spline, trechos em arco na polilinha; camadas e cor; snaps de centro, perpendicular, tangente e mais próximo; rastreamento polar; entrada dinâmica; malha das curvas (MESH); projeto na versão 2 | 015 | implementando |
| 017 | drafting-edit | Rotacionar, espelhar, escalar, offset, trim, estender, fillet, chanfro, matriz, explodir, unir; grips; seleção por janela/cruzamento | 016 | implementando |
| 018 | drafting-measure | Distância, ângulo, área (DIST, MEASUREGEOM, AREA); cotas linear, alinhada, angular, de raio e de diâmetro, associativas, com estilos de cota com nome; projeto na versão 3 | 016 | implementando |
| 019 | ucs-regions | Planos de trabalho (UCS) com nome e PLAN; regiões com furos (REGION), booleanas de regiões, MASSPROP de regiões; projeto na versão 4 | 017, 018 | implementando |
| 019b | solids-modeling | Extrusão, revolução, primitivas (bloco, cilindro, esfera, cone, cunha, toro), booleanas de sólidos, SLICE, concordância e chanfro de arestas, sólidos na tela | 019 | implementando |
| 020 | cad-import-export | Importar STEP e IGES com relatório de entidades ignoradas e reparo; exportar STEP (o DXF foi feito e retirado em 2026-12-26, ADR 0029) | 019b | implementando |

## v0.4 — Malha 2D e sólidos 2D

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 021 | mesh-structured-2d | Malha transfinita (quad/tri) em regiões | 019 | implementando |
| 022 | mesh-delaunay-2d | Delaunay restrito + refinamento, controle de tamanho, recombinação em quads | 019 | implementando |
| 023 | mesh-quality | Métricas de qualidade, destaque de elementos ruins, `MeshRunner` | 021, 022 | implementando |
| 024 | elasticity-2d | T3/Q4: estado plano e axissimétrico, tensões, von Mises, benchmarks | 006, 022 | implementando |

## v0.5 — Sólidos 3D

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 025 | elasticity-3d | Tet4, Hex8, Wedge6; solver iterativo (CG); solução de problemas 3D grandes (o solver direto da 006 atende até ~25 mil GDL) | 024 | implementando |
| 026 | mesh-sweep-3d | Malha por varredura (Hex8/Wedge6) de sólidos e regiões, conforme entre sólidos que se tocam; atribuições às faces dos sólidos | 019b, 022, 025 | implementando |
| 027 | mesh-surface | Entidade superfície (importada, EXTRUDE/REVOLVE de curvas abertas, EDGESURF, PLANESURF, EXTRACTFACES) e malha `Tri3`/`Quad4` de superfícies e da pele dos sólidos, no espaço paramétrico, ligada às barras e aos sólidos varridos | 022, 026 | implementando |

## v0.6 — Elementos quadráticos

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 028 | quadratic-solids | T6, Q8, Tet10, Hex20; testes de convergência | 025 | implementando |
| 029 | quadratic-meshing | Elevação de ordem com nós sobre a geometria (correção e volta à corda), família Lagrange com `Pyramid14`; render adaptativo de faces curvas | 023, 027, 028 | implementando |

## v0.8 — Modal e dinâmica

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 032 | mass-matrices | Massa consistente e concentrada para todos os elementos | 008, 025 | implementando |
| 033 | modal-analysis | Frequências naturais e modos animados de qualquer modelo (Lanczos próprio), massas efetivas, massas pontuais | 032 | implementando |
| 034 | transient-dynamics | Resposta no tempo de qualquer modelo (Newmark e superposição modal), amortecimento de Rayleigh, funções do tempo por caso, aceleração da base, animação e gráfico no tempo | 033 | implementando |

## Vigas com empenamento (versão a definir)

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 008d | beam-warping | Torção com empenamento (7º GDL, Vlasov) em vigas retas e curvas: condições por ponta, bimomento, tensões de empenamento; parte do núcleo já existe da 008b (Iw, ω e o motor exato). Também a flexo-torção (instabilidade lateral com torção) e o termo de Wagner na segunda ordem e na flambagem, vindos da 008c | 008b, 008c | concluída |

## Térmica (adiada, versão a definir)

Adiada pelo mantenedor em 2026-12-26: o aplicativo fica só na mecânica por
enquanto. A próxima feature é a 032.

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 030 | heat-steady | Condução estacionária 2D/3D; temperatura, fluxo, convecção | 025 | adiada |
| 031 | heat-transient | Integração no tempo (θ-method), resultados por passo, animação | 030 | adiada |

## v0.9 — Placas e cascas

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 035 | shell-elements | Cascas MITC triangular e quadrilateral, espessura, benchmarks de locking | 008, 027 | implementando |
| 036 | mixed-models | Compatibilização barra + casca + sólido no mesmo modelo | 025, 035 | implementando |

## v1.0 — Malha 3D não estruturada e distribuição

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 037 | mesh-delaunay-3d | Tetraedros por Delaunay 3D com recuperação de fronteira e refinamento | 027 | implementando |
| 038 | performance | Metas REQ-G-20 a REQ-G-22: perfis, paralelismo, solver externo opcional | 025, 037 | implementando |
| 039 | packaging | Instaladores por plataforma (windeployqt, macdeployqt, AppImage) | 014 | planejada |
| 041 | language | Interface em inglês por padrão, com o português como opção em Tools ▸ Language, e tradução completa | 001 | implementando |

## Pendências de features anteriores

Itens deixados fora de uma feature por decisão do mantenedor, a incluir nas
tarefas da feature indicada (ou de uma nova) quando ela for especificada.

| Origem | Item | Destino sugerido |
|--------|------|------------------|
| 008c | Grandes deslocamentos e rotações de barras (corrotacional), pós-flambagem e controle por comprimento de arco | 008e |
| 008c | Cargas que acompanham a deformação (pressão hidrostática) | 008e |
| 008d | O efeito da rotação da seção antes da flambagem lateral (a segunda ordem P-δ da 008d o deixa de fora: 0,7% a 3,7% num balanço com EIy/EIz = 0,05, contra a barra exata não linear) | 008e |
| 008c | Imperfeições iniciais: curvatura inicial, cargas nocionais e imperfeição pelo modo de flambagem | 010 ou feature própria após a 008c |
| 008c | Combinações de casos de carga (a segunda ordem não superpõe) | 010 / 011 |
| 008c | Flambagem da própria barra de treliça entre os nós (hoje: modelar como viga) | 010 (aviso ou opção na atribuição) |
| 009, 010, 011, 012, 013, 014, 018 | Tradução pt_BR dos textos do comando MESH (009), da preparação do modelo (010), da análise (011), da exibição de resultados (012), dos diagramas e seções (013), dos arquivos de projeto (014: menu File, recentes, autosalvamento, recuperação e exportação VTU) e das cotas (018: os pedidos, as opções e as mensagens dos comandos novos, o dock Dimension Styles e as propriedades; os menus já estão no `.ts`), já por `tr()` | Uma passada de traduções |
| 009, 010, 011, 012, 013, 014 | Roteiros manuais na interface, adiados pelo mantenedor (código, testes e CI prontos): o MESH (009 T14), a preparação do modelo (010 T23, com os FPS de 10⁴ cargas), a análise (011 T19, com o AC-6: menu, progresso, Esc, dock Results e 10⁵ linhas) e a exibição de resultados (012 T19, com o AC-8 e o NFR-012-01: deformada, cores e faixas, animação, reações, consulta e 30 FPS com o pórtico grande) e os diagramas e seções (013 T16, com o AC-8 e os NFR-013-01 e 02: os seis diagramas e os rótulos, a seção extrudada no modelo e no resultado, a deformada da seção e o aviso de linhas, e 30 FPS com o pórtico grande e com 10⁴ barras) e os arquivos de projeto (014 T25, com o AC-10: menus e atalhos, arrastar, progresso, matar o processo e recuperar, ParaView, e os 30 FPS do NFR-005-02 com o `nfr_005_02.femapp` que o `bench_project_file` grava). As seis features só passam a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.2 |
| 016, 017, 018 | Roteiros manuais do desenho, adiados pelo mantenedor (código e testes prontos): as entidades, camadas, snaps novos, rastreamento polar e entrada dinâmica (016 T39, com o AC-9 e o NFR-016-04), a edição (017 T30, com o AC-8: os comandos novos pelo mouse, pela linha de comando e pela entrada dinâmica, TRIM e EXTEND com a cerca num pórtico 3D, os grips nos cinco modos e as atribuições que seguem as peças) e as cotas e medições (018 T30, com o AC-8 e o NFR-018-03: cotar um pórtico 3D nas vistas Front e Top com os cinco tipos, as cotas que seguem MOVE, grips, TRIM, EXPLODE e JOIN, DIST, MEASUREGEOM e AREA, a troca de estilo, salvar e reabrir, e os 30 FPS com 10 mil cotas). As três features só passam a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.3 |
| 019 | Roteiro manual dos UCS e das regiões, adiado pelo mantenedor (código e testes prontos): 019 T36, com o AC-10 e o NFR-019-04: num pórtico 3D, um UCS por três pontos numa face inclinada, desenhar e cotar nela, salvar o UCS com nome e voltar a ele, o PLAN, regiões com furos, as booleanas, o MASSPROP e o EXPLODE, salvar e reabrir, as linhas no plano visíveis sobre o preenchimento e os 30 FPS com 1 mil regiões. A feature só passa a `concluída` depois dele | Uma sessão de testes manuais, antes de fechar a v0.3 |
| 019b | Roteiro manual dos sólidos, adiado pelo mantenedor (código e testes prontos): 019b T33, com o AC-8 e o NFR-019b-04: a base de um pilar (bloco com quatro furos por SUBTRACT, arestas concordadas), uma peça por REVOLVE de uma região, um perfil extrudado num UCS inclinado, o SLICE, o MASSPROP, os dois estilos visuais e as isolinhas, salvar e reabrir, e os 30 FPS com 1 mil sólidos. A feature só passa a `concluída` depois dele | Uma sessão de testes manuais, antes de fechar a v0.3 |
| 020 | Roteiro manual da troca de arquivos de CAD, adiado pelo mantenedor (código e testes prontos): 020 T29, com o AC-7 e o NFR-020-04: importar um STEP de montagem real, ler o relatório, malhar o importado; exportar em STEP e abrir no FreeCAD. Também pendentes: o arquivo de referência do NIST (T10), que depende de download autorizado, e o CI (T90). A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.3 |
| 021 | Roteiro manual da malha estruturada, adiado pelo mantenedor (código e testes prontos): 021 T13, com o AC-8 e o NFR-021-01: malhar uma chapa com furo dividida em quatro regiões com uma viga na borda, escolher os cantos de um disco no MESHREGION e os 30 FPS com 1 milhão de `Quad4`. O CI nas três plataformas (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.3 |
| 022 | Roteiro manual da malha livre, adiado pelo mantenedor (código e testes prontos): 022 T13, com o AC-9: uma chapa com furos e um enrijecedor em malha livre `Tri` e `Quad`, vizinha de uma região estruturada, o tamanho no MESHREGION e no painel. O CI nas três plataformas (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.3 |
| 023 | Roteiro manual da qualidade da malha, adiado pelo mantenedor (código e testes prontos): 023 T13, com o AC-9 e o NFR-023-02: uma chapa com furos em `Quad4` e um `.msh` 3D de tetraedros importado; o modo By Quality com cada métrica, o destaque, o painel, Zoom to Worst; um MESH de 1 milhão de elementos cancelado no meio; os 30 FPS. O CI nas três plataformas (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.3 |
| 024 | Roteiro manual da elasticidade 2D, adiado pelo mantenedor (código e testes prontos): 024 T16, com o AC-9. O CI nas três plataformas (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.4 |
| 025 | Roteiro manual da elasticidade 3D, adiado pelo mantenedor (código e testes prontos): 025 T16, com o AC-9: uma peça importada do Gmsh com grupos, pressão, apoio e base elástica por faces clicadas, o iterativo com o progresso e o Cancel, a superfície e o plano de corte pintados, a consulta e os 30 FPS. O CI nas três plataformas (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.5 |
| 026 | Roteiro manual da malha por varredura, adiado pelo mantenedor (código e testes prontos): 026 T22, com o AC-9 e o NFR-026-05: desenhar um suporte, cortá-lo com o SLICE, malhar, pôr material, apoio e pressão pelas faces, calcular, mudar o tamanho e calcular de novo; uma peça de um STEP; uma região varrida; os 30 FPS com 1 milhão de `Hex8`. O CI nas três plataformas (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.5 |
| 032 | O CI nas três plataformas (032 T90). A feature só passa a `concluída` depois dele; não tem roteiro manual (nada na interface) | O próximo push |
| 033 | Roteiro manual da análise modal (033 T08, AC-7): um pórtico com uma massa pontual e uma peça 3D, os modos animados, salvar, reabrir e abrir os `.vtu` no ParaView. O CI (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.8 |
| 034 | Roteiro manual da análise transiente (034 T08, AC-6): um pórtico com carga súbita e outro sacudido pela base, a animação, o gráfico de um nó, salvar, reabrir e o ParaView. O CI (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.8 |
| 035 | Roteiro manual das cascas (035 T09, AC-7): uma laje com pressão e bordas apoiadas, uma cobertura cilíndrica enrijecida por vigas, os esforços, topo e base, salvar, reabrir e o ParaView. O CI (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.9 |
| 036 | Roteiro manual dos modelos mistos (036 T09, AC-6): um pilar de barra e uma parede de casca sobre um bloco, uma laje com vigas afastadas, salvar, reabrir e o ParaView. O CI (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.9 |
| 037 | Roteiro manual dos tetraedros (037 T12, AC-6): uma peça de um STEP que não se varre, com material, apoio e pressão pelas faces, linear e quadrática, salvar e reabrir. O CI (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.9 |
| 037 | Triângulos finos que a malha de superfície (027) faz junto aos polos de uma esfera; os tetraedros sobre eles ficam ruins (jacobiano escalado de até 0,05) | A definir |
| 038 | Roteiro manual do desempenho (038 T16, AC-9): um sólido grande com a placa de vídeo ligada e desligada, o relatório, o Cancel, salvar e reabrir. O CI (T90) também falta. A feature só passa a `concluída` depois deles | Uma sessão de testes manuais, antes de fechar a v0.9 |
| 038 | Paralelizar o preenchimento de um só sólido com tetraedros (8 s por milhão); salvar em partes também no formato de texto | A definir |
| 036 | Espalhar a carga de um pilar pela sua seção na casca. Hoje os dois dividem um nó, e os giros por momento e torção dependem da malha. O mantenedor deixou para depois (2026-12-28) | A decidir pelo mantenedor |
| 035 | A espessura das cascas desenhada em 3D (opcional na `architecture.md`) | A definir |

## Pós-1.0

Features já especificadas que ficam para depois da 1.0, por decisão do
mantenedor. Retomam do ponto em que pararam.

| Nº | Feature | Entrega | Depende de | Status |
|----|---------|---------|------------|--------|
| 008e | beam-nonlinear-geometry | Análise geometricamente não linear de barras e vigas retas e curvas (corrotacional ou lagrangiana total, passos de carga e controle por comprimento de arco): grandes deslocamentos e rotações, o efeito da rotação da seção antes da flambagem (Kirby e Nethercot), pós-flambagem e cargas que acompanham a deformação; verificada contra a barra exata não linear da T24b da 008d. Decidida pelo mantenedor em 2026-11-22; requisitos aprovados e design em rascunho, adiada para depois da 1.0 pelo mantenedor em 2026-11-22 | 008d | adiada |

## Pós-1.0 (ideias, sem ordem)

- Troca de desenhos com o AutoCAD (DXF ou DWG)
- Blocos, hachuras e cotas avançadas no módulo de desenho
- Não linearidade geométrica e de material, contato
- Flambagem de cascas e sólidos
- Acoplamento termomecânico
- Cortes, isosuperfícies
- Solver em GPU
