# Pliki dla kontrolera KUKA (KR C4, KSS 8.x, KUKA.Ethernet KRL 3.0)

| Plik w repo | Gdzie na kontrolerze |
|---|---|
| `EthernetKRL/RosState.xml` | `C:\KRC\ROBOTER\Config\User\Common\EthernetKRL\RosState.xml` |
| `EthernetKRL/RosCmd.xml` | `C:\KRC\ROBOTER\Config\User\Common\EthernetKRL\RosCmd.xml` |
| `Program/ros_bridge.src` + `.dat` | `KRC:\R1\Program\RosBridge\` |
| `Program/ros_state.src` + `.dat` | `KRC:\R1\Program\RosBridge\` |
| `sps_snippet.src` | **nie kopiować** – dwie linie do wklejenia w `KRC:\R1\System\sps.sub` |

## Wymagania

- Zainstalowana opcja **KUKA.Ethernet KRL 3.0** (Start-up > Additional software).
- Sieć przez **KLI** (X66 lub X67.x). Komputer z ROS w tej samej podsieci co KLI.
- Grupa użytkownika **Expert**, tryb **T1**.

## Instalacja krok po kroku

1. **Adres IP.** W obu plikach XML ustaw `<INTERNAL><IP>` na adres KLI kontrolera
   (domyślnie wpisany jest `172.31.1.147`). Ten sam adres wpisz w `config/kuka_bridge.yaml` (`robot_ip`).
2. **Porty.** `54600` (stan) i `54601` (komendy). EKI jako serwer akceptuje tylko porty 54600–54615.
3. **Flagi i timer** – sprawdź, czy nie są używane przez inne programy:
   - `$FLAG[40]` RosState połączony, `$FLAG[41]` przyszedł override, `$FLAG[42]` przyszedł abort
   - `$FLAG[50]` RosCmd połączony, `$FLAG[51]` przyszła komenda
   - `$TIMER[20]` takt wysyłania stanu, przerwanie o priorytecie `91`

   Jeśli coś koliduje, zmień numer we **wszystkich** miejscach (XML + oba pliki `.src`).
4. Skopiuj pliki XML i programy (WorkVisual albo pendrive w trybie Expert).
5. **Submit (SPS).** Otwórz `KRC:\R1\System\sps.sub` i dodaj dwie linie z `sps_snippet.src`
   (`ros_state_init()` w `USER INIT`, `ros_state_cycle()` w `USER PLC`). Zatrzymaj i ponownie
   wybierz interpreter Submit (lub zrestartuj kontroler).
6. **Limity robota** w `ros_bridge.dat`: `ROS_MAX_PTP_VEL` [%], `ROS_PTP_ACC` [%],
   `ROS_MAX_LIN_VEL` [m/s], `ROS_STATE_PERIOD_MS`. Działają niezależnie od limitów po stronie PC.
7. Wybierz program `ros_bridge` i uruchom go w **T1** (przejazd BCO wykonuje `PTP $AXIS_ACT`,
   robot się nie rusza). Program czeka na komendy w nieskończonej pętli.

## Jak to działa

```
 PC (klient TCP)                                KRC (serwer TCP, EKI)
 ───────────────                                ──────────────────────
 KukaClient ── RosState :54600 ───────────────▶ ros_state.src  (interpreter Submit)
            ◀── <RobotState> co 20 ms ──────────   $POS_ACT, $AXIS_ACT, $OV_PRO, ...
            ── <RobotControl><Ov>/<Abort> ─────▶   $OV_PRO / $FLAG[42]

            ── RosCmd   :54601 ───────────────▶ ros_bridge.src (interpreter robota)
            ── <RobotCommand> (kolejka FIFO) ──▶   PTP / LIN
            ◀── <RobotAck> 1/2/-1/-2 ───────────   accepted / done / rejected / aborted
```

- Stan wysyła Submit, bo interpreter robota jest zajęty ruchem (instrukcje EKI wykonują się w przebiegu wstępnym).
- Komendy trafiają do pamięci EKI (FIFO, maks. 16 rekordów) i są wykonywane po kolei.
  PC pilnuje, żeby w locie było maksymalnie `max_inflight_commands` komend.
- Program zawsze czyta **wszystkie** elementy rekordu, więc PC zawsze wysyła komplet pól –
  inaczej kolejki poszczególnych elementów rozjechałyby się.
- Po zerwaniu połączenia bufor komend jest czyszczony – stare komendy nigdy się nie wykonają.
- `Abort` ustawia `$FLAG[42]` → przerwanie 91 → `BRAKE` + `RESUME`, kolejka jest kasowana.

## Uwagi bezpieczeństwa

- Abort z GUI/ROS **nie jest funkcją bezpieczeństwa**. Funkcją bezpieczeństwa jest wyłącznik awaryjny.
- Pierwsze testy: T1, override 5–10 %, ręka na przycisku zezwolenia, nikogo w celi.
- Cele kartezjańskie poza zasięgiem zatrzymują program błędem – trzeba go potwierdzić i uruchomić ponownie.
- Pliki KRL nie były uruchamiane na prawdziwym kontrolerze – przejrzyj je przed pierwszym użyciem.
