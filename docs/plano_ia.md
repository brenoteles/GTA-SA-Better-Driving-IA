# Plano: a IA de trânsito refeita do zero

Estado em 2026-12-02. Objetivo do usuário: uma IA que dirija tão rápido quanto e de forma mais esperta que a do GTA VI,
principalmente **no meio de muitos carros**: seguir a faixa com precisão, trocar de faixa só quando vale a pena, ceder e
passar na hora certa, não bater.

## Diagnóstico da versão antiga (antes do Brain)

- Dezenas de camadas empilhadas sobre a IA do jogo: raios de sensor, IDM, ~15 limitadores de velocidade, o controle de
  velocidade do próprio jogo (cruise speed), rede neural no volante, regras de fila, crashout, bypass...
- Cada carro só "vê" o que o raio pega à frente; ninguém sabe o que o outro pretende fazer.
- Medido na Cidade de testes (18/11): 5,9 a 9,6 colisões/min; a maioria contato lateral em fila e "deriva na curva",
  carros oscilando gás/freio parados na fila, 2,9-3,8 trocas de faixa por veículo-km.

## Arquitetura nova (Brain.h) — o que já existe

| Camada | Como funciona | Estado |
|---|---|---|
| Mundo | uma vez por frame: todo veículo e pedestre, posição, velocidade, tamanho e **a trajetória que pretende fazer** (intenção publicada pelos carros do Brain; os demais: rumo e taxa de guinada) | feito |
| Previsão | posições de cada vizinho a cada 0,25 s até 5 s, partindo da posição real, projetadas no meu caminho (corredor) | feito |
| Líder | IDM+ com a frenagem planejada do líder conhecida (V2V: reage antes da velocidade cair) | feito |
| Fusões no mesmo sentido | quem está à frente no ponto de entrada é líder; lado a lado: quem mantém a faixa passa, quem troca desiste | feito |
| Cruzamentos | prioridade decidida uma vez por par (já dentro, semáforo, mantém faixa > troca, reto > conversão, quem chega antes, índice), mantida 1,5 s; quem cede planeja no espaço-tempo com frenagem de recuo | feito, em ajuste |
| Semáforos | linha de parada como carro parado (amarelo: para se dá) | feito |
| Curvas | perfil de velocidade da própria trajetória (passada para trás), curvas fechadas no máx. 0,4-0,6 g; sem gás enquanto vira forte | feito |
| Faixas | MOBIL: troca só com ganho real de aceleração, cortesia com quem vem atrás, segurança; intervalo mínimo 8 s; não volta para a faixa que deixou por 12 s; rota tem prioridade | feito |
| Volante | pure pursuit do eixo traseiro na intenção em qualquer velocidade + afastamento lateral de quem está perto demais | feito |
| Pedais | aceleração planejada -> gás/freio direto (feedforward aprendido + integral), ABS/TC | feito |

Testes até agora (Cidade de testes, Sandking FAST): 18/min (1º, bugs) -> ~4-6/min (2º) -> 12/min (3º: volante do jogo em
curva fechada, revertido). Gargalo atual: o cruzamento J8 (fim da Av. B 3+3 afunilando para 1+1 com retorno).

## Fases

### Fase 1 — Fechar o Brain (dias)
1. Zerar os bugs de interação que os testes mostram (cada colisão classificada por causa; uma correção por teste).
2. Métrica única por teste: colisões/min por causa, trocas de faixa/veículo-km, quase-colisões (TTC < 1 s), frenagens
   > 6 m/s², tempo da viagem do carro de teste, velocidade média. Comparar A/B com `Brain = 0`.
3. Metas: Cidade de testes < 1 colisão/min, ≤ 1,5 trocas/veículo-km, zero carro parado > 30 s sem semáforo; Grove ->
   Bayside no tempo da melhor versão antiga (7,2 min) com ≤ 1 colisão do carro de teste.

### Fase 2 — Tirar a IA original do caminho (REA + Ghidra)
Hoje o Brain ainda corrige a saída do jogo (`FollowPathHook` sobrescreve volante/pedais, cruise speed para o jogo não
dar ré). O próximo passo é ser o único a decidir:
1. Com o REA, mapear e confirmar no executável 1.0 US: `CCarCtrl::SteerAICarWithPhysics` (despacho por TempAction),
   `SteerAICarWithPhysicsFollowPath` (0x434900), `CCarAI::UpdateCarAI` (ré automática a 0x41FA99),
   `CCarCtrl::SlowCarDownForCarsSectorList`/`SlowCarDownForOtherCar`, `PickNextNodeRandomly` (0x42DAB0..),
   `JoinCarWithRoadSystem`, e quem escreve `m_nCurrentLane/m_nNextLane`.
2. Substituir por ganchos próprios: o jogo só aplica física; troca de nó/rota, lane, frear por carros e "destravar"
   passam a ser do Brain. Some o cruise speed, o NaN com cruise 0 e as ré-surpresa.
3. Manter um interruptor no ini para voltar à IA original (comparação A/B e segurança).

### Fase 3 — Geometria de verdade: grafo de faixas
1. Grafo por faixa (não por nó): cada link do jogo vira N faixas com centro, largura e limites medidos
   (road_width.py / roadedges já medem o asfalto).
2. Conectores dentro do cruzamento: uma curva (Bézier/clotoide) para cada par faixa-de-entrada -> faixa-de-saída
   permitido, com raio real -> velocidade de curva exata e intenção exata na conversão (hoje a spline pelos nós corta).
3. Zonas de conflito pré-calculadas por cruzamento (pares de conectores que se cruzam ou se fundem) -> **gerente de
   cruzamento por reserva de tempo** (AIM, Dresner & Stone): cada carro pede uma janela de passagem, sem deadlock, com
   semáforo virando só mais uma regra de prioridade. Rotatórias e retornos (como o J8) com a mesma lógica.
4. Faixas obrigatórias por destino calculadas no grafo (qual faixa leva à saída), com zíper nas faixas que acabam.

### Fase 4 — Planejador de trajetória (o "cérebro de piloto")
1. Planejador de amostragem em coordenadas de Frenet (deslocamento lateral x perfil de velocidade, 3-5 s), avaliado
   contra a previsão de todos: custo = progresso + conforto (jerk, g lateral) + distância de segurança + regras.
   Permite desviar de carro parado/acidente dentro da faixa e trocas de faixa suaves com a velocidade certa.
2. Previsão multi-hipótese para quem não é do Brain (o jogador acima de tudo): seguir faixa / velocidade constante /
   curva constante, com probabilidade; o Brain assume a pior plausível perto do jogador.
3. RSS (Responsibility-Sensitive Safety) como verificação final: distância segura longitudinal e lateral sempre.

### Fase 5 — Controle do carro no limite (do banco de provas para o trânsito)
1. Modelo aprendido por modelo de carro: mapa gás->aceleração por marcha/velocidade, freio->desaceleração com o
   ponto de travar (ABS do banco de provas), ganho de volante/subesterço, aderência real (10 x adesão x tração).
2. Perfil de velocidade estilo TUM (aceleração pra frente, frenagem pra trás, elipse de atrito) em toda a rota.
3. Volante por MPC curto (1-2 s) acima de ~80 km/h; pure pursuit em baixa.
4. Pilotos rápidos usam até ~85-90% da aderência em curvas abertas sem trânsito ao lado; com carros ao lado, menos.

### Fase 6 — Personalidade e cooperação
1. Perfis mapeados em parâmetros do Brain (headway, cortesia MOBIL, limiar de troca, uso de aderência, margem de
   prioridade), com variação por motorista.
2. Impaciência: tempo parado aumenta a agressividade aos poucos (aceita brechas menores, buzina).
3. Cooperação explícita: abrir espaço para quem sinaliza (o seguidor recebe "pedido" pela intenção publicada), zíper,
   dar passagem a ambulância/polícia, sair da frente de quem vem muito mais rápido na faixa da esquerda.
4. Reação ao jogador: prever, buzinar, desviar, não fechar o jogador.

### Fase 7 — População, desempenho e robustez
1. Spawn só em brechas compatíveis com o fluxo (hoje ainda há colisões "just spawned"), na velocidade do fluxo.
2. Orçamento por frame (< 3 ms para 100 carros): carros longe da câmera planejam a cada 3 frames, mundo em grade.
3. Destravamento próprio (sem crashout cego): detectar deadlock no grafo de espera e liberar quem tem saída.

### Fase 8 — Bateria de testes por cenário
Cenários curtos e repetíveis na Cidade de testes, cada um com nota: fila em semáforo, conversão à esquerda sem
proteção, cruzamento sem semáforo com 4 chegadas, fusão de rampa, faixa que acaba, carro parado na faixa, frenagem
brusca do líder, corte de frente, retorno (J8), rodovia densa com trocas. Depois Grove -> Bayside completo.
Cada mudança: um teste, uma variável (regra do projeto).

## Ordem sugerida
Fase 1 agora (até a Cidade de testes ficar < 1 colisão/min) -> Fase 2 (REA, tirar a IA original) -> Fase 3 (grafo de
faixas e gerente de cruzamento: maior ganho em colisões) -> Fase 5 (velocidade) -> Fase 4 (planejador) -> 6 -> 7, com a
Fase 8 crescendo junto.
