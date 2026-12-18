# Arquivos DXF dos testes (feature 020)

Gerados pelo `make.py` desta pasta (`python make.py`), sem dependências.
O design pedia o `ezdxf` para gerá-los; ele não está instalado na máquina
de desenvolvimento, então o `make.py` escreve cada versão à mão, com a
estrutura dela (*handles* e marcadores de subclasse a partir do R2000, o
texto em UTF-8 a partir do 2007, CR LF em algumas). No CI, o `ezdxf` audita
os DXF que o femapp grava (`tests/tools/audit_dxf.py`).

- `r12.dxf` a `r2018.dxf` — a mesma planta em cada versão: uma reta e um
  círculo na camada "Paredes é" (vermelha), um arco de raio 5, um ponto,
  uma polilinha fechada com um bulge e um MTEXT (deixado de fora), em mm
  (o R12 não tem `$INSUNITS`).
- `truncated.dxf`, `bad_code.dxf` (código ilegível na linha 9),
  `bad_number.dxf` (número inválido na linha 14), `recursive.dxf` (um
  bloco que se insere), `version.dxf` (AC1006) e `zero_scale.dxf` (um
  INSERT de escala zero).
