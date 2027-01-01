# Requisitos — 041 language

Status: aprovado · Data: 2026-12-30

Pedido do mantenedor em 2026-12-30: "Put all in English and then add an option to
Portuguese", em todo o programa. Substitui a escolha pelo idioma do sistema do
REQ-001-17.

## 1. Contexto e objetivo

Com o sistema em português, a interface misturava os dois idiomas: 774 textos não
tinham tradução. O programa passa a abrir em inglês, com o português como opção, e
cada idioma aparece por inteiro.

## 2. Histórias de usuário

- **US-1** Como usuário, quero a interface inteira em um só idioma, para não ler
  menus misturados.
- **US-2** Como usuário, quero escolher o português, para usar o programa na minha
  língua.

## 3. Requisitos funcionais (EARS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-041-01 | O sistema DEVE abrir em inglês, qualquer que seja o idioma do sistema operacional, até que outro idioma seja escolhido. | US-1 |
| REQ-041-02 | O sistema DEVE oferecer em Tools ▸ Language os idiomas English e Português (Brasil), com o escolhido marcado. | US-2 |
| REQ-041-03 | QUANDO o usuário escolhe outro idioma, O sistema DEVE guardá-lo e avisar que ele vale na próxima abertura do programa. | US-2 |
| REQ-041-04 | ENQUANTO o português está em uso, O sistema DEVE mostrar em português os menus, diálogos, painéis, a linha de comando e as mensagens da conferência, da análise e da importação de malhas. | US-1 |
| REQ-041-05 | O sistema DEVE escrever os números e as datas dos resultados na forma do idioma em uso (ponto decimal em inglês, vírgula em português). | US-1 |
| REQ-041-06 | O sistema DEVE manter os nomes dos comandos digitados e as letras das opções iguais nos dois idiomas. | US-1 |

## 4. Critérios de aceite

- [x] **AC-1** (REQ-041-01) Sem escolha guardada, em um sistema em português, os menus estão em inglês.
- [x] **AC-2** (REQ-041-02, 03) A escolha é guardada e volta marcada.
- [x] **AC-3** (REQ-041-04) Todo texto `tr()` do código tem tradução terminada no `.ts`.
- [x] **AC-4** (REQ-041-04) Mensagens reais do núcleo saem em português, com os nomes entre aspas intactos.

## 5. Fora de escopo

- Trocar o idioma sem reabrir o programa.
- O detalhe técnico de um arquivo de projeto danificado (campo e posição), que
  continua em inglês depois da mensagem traduzida.

## 6. Decisões

- `core`, `setup` e `io` não usam Qt e montam as mensagens em inglês, com frases
  fixas, números e nomes. `engineText` traduz as frases conhecidas onde a mensagem é
  mostrada; o que não conhece fica em inglês.
- Os textos do próprio Qt (botões dos diálogos) vêm das traduções do Qt, em arquivos
  ao lado do executável.
