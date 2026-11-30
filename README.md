# kuka_agilus_bridge

Most komunikacyjny **KUKA Agilus (KR C4, KSS 8.x) ↔ ROS 2** oparty na **KUKA.Ethernet KRL 3.0 (EKI)**,
z aplikacją okienkową w **Dear ImGui**.

```
┌────────────── PC (Linux) ───────────────────────────────┐        ┌──────── KR C4 ─────────┐
│                                                         │        │                        │
│  app/ kuka_gui (ImGui) ──┐                              │  TCP   │  ros_state.src (SPS)   │
│                          ├─▶ KukaClient ─ EkiChannel ×2 ├───────▶│  ros_bridge.src (R1)   │
│  ROS 2: KukaBridgeNode ──┘   (communication/)           │  XML   │  EthernetKRL/*.xml     │
│     joint_states, tcp_pose, joint_command, ...          │        │                        │
└─────────────────────────────────────────────────────────┘        └────────────────────────┘
```

## Dlaczego C++17

- **Dear ImGui** jest biblioteką C++ – aplikacja okienkowa i tak musi być w C++.
- **rclcpp** (ROS 2) to natywne API C++; GUI i węzeł ROS mogą działać w **jednym procesie**
  i dzielić jedno połączenie z robotem (EKI jako serwer przyjmuje tylko jednego klienta na kanał).
- Gniazda TCP i parsowanie XML to kilkaset linii kodu bez zewnętrznych zależności.
- C++17 kompiluje się na ROS 2 Humble, Jazzy i Lyrical bez zmian.

Po stronie robota wybór nie istnieje: **KRL** + pliki konfiguracyjne **XML** EKI (`kuka/`).
Python przyda się najwyżej do skryptów testowych i plików launch.

## Fundament projektu

1. **Kontrakt protokołu** – `kuka/EthernetKRL/RosState.xml` i `RosCmd.xml` definiują, jakie XML-e
   płyną w obie strony. `communication/include/kuka_bridge/messages.hpp` jest ich lustrzanym odbiciem.
   Każda zmiana protokołu = zmiana w obu miejscach.
2. **Dwa kanały EKI** – stan (Submit, cyklicznie ~50 Hz) i komendy (interpreter robota, kolejka FIFO
   z potwierdzeniami). Rozdzielenie wynika z tego, że interpreter robota jest zajęty ruchem.
3. **Biblioteka `kuka_comm` niezależna od ROS i GUI** – cała logika (TCP, XML, kolejka komend,
   statusy) jest w jednym miejscu i jest testowana automatycznie z symulatorem robota.

### Protokół

| Kanał | Port KRC | Kierunek | Wiadomość |
|---|---|---|---|
| RosState | 54600 | robot → PC | `<RobotState><Pos X.. C../><Axis A1..A6/><Status Mode Ov Tool Base Peri Busy CmdId Seq/></RobotState>` |
| RosState | 54600 | PC → robot | `<RobotControl><Ov>50</Ov></RobotControl>`, `<RobotControl><Abort>1</Abort></RobotControl>` |
| RosCmd | 54601 | PC → robot | `<RobotCommand><Id/><Type/><Vel/><Tool/><Base/><Axis A1..A6/><Pos X..C/></RobotCommand>` |
| RosCmd | 54601 | robot → PC | `<RobotAck><Id/><Status/></RobotAck>` |

`Type`: 1 = PTP do osi, 2 = PTP kartezjański, 3 = LIN. `Vel`: % dla PTP, mm/s dla LIN.
`Status`: 1 przyjęta, 2 wykonana, −1 odrzucona, −2 przerwana. Jednostki KUKA: mm, stopnie, kąty A/B/C (Z-Y-X).

## Struktura

```
app/              aplikacja ImGui (GLFW + OpenGL 3)
communication/
  include/ src/   kuka_comm: XML, TCP, EkiChannel, KukaClient, konfiguracja, przeliczenia ABC↔kwaternion,
                  kinematyka KR 6 R900 sixx (FK + analityczna IK)
  sim/            symulator kontrolera (praca bez robota)
  ros2/           węzeł ROS 2 + pliki launch (kuka_bridge, kuka_rviz)
  tests/          testy jednostkowe i integracyjne (klient ↔ symulator przez TCP)
config/           kuka_bridge.yaml – wspólny dla GUI i ROS 2
  urdf/           model KR 6 R900 sixx (proste bryły, kinematyka z ROS-Industrial kuka_experimental)
  rviz/           konfiguracja RViz
kuka/             pliki do wgrania na kontroler (KRL + XML EKI) – patrz kuka/README.md
CMakeLists.txt    budowanie (zwykły CMake albo colcon)
package.xml       manifest pakietu ROS 2
```

## Budowanie

Zależności systemowe (Ubuntu):

```bash
sudo apt install build-essential cmake git libglfw3-dev libgl1-mesa-dev
```

Dear ImGui jest pobierany automatycznie przez CMake (tag `v1.91.8`). Zamiast tego można dodać go
jako submoduł: `git submodule add https://github.com/ocornut/imgui app/external/imgui`.

**Bez ROS 2** (GUI + symulator + testy):

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

**Z ROS 2** (Jazzy na Ubuntu 24.04 lub Lyrical na 26.04; Humble też powinien działać):

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <url-tego-repo> kuka_agilus_bridge
cd ~/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths src -y --ignore-src
colcon build --packages-select kuka_agilus_bridge
source install/setup.bash
```

## Uruchamianie

```bash
# 1. symulator kontrolera (bez robota)
./build/communication/kuka_sim_robot            # albo: ros2 run kuka_agilus_bridge kuka_sim_robot

# 2. GUI (w ROS 2 od razu wystawia też topiki)
./build/app/kuka_gui --config config/kuka_bridge.yaml
ros2 run kuka_agilus_bridge kuka_gui --config config/kuka_bridge.yaml

# 3. albo sam węzeł ROS 2 bez okna
ros2 launch kuka_agilus_bridge kuka_bridge.launch.py              # prawdziwy robot
ros2 launch kuka_agilus_bridge kuka_bridge.launch.py use_sim:=true
```

GUI ma też wbudowany symulator (checkbox *Built-in simulator* w oknie *Connection* albo flaga `--sim`).

### Wizualizacja w RViz

```bash
ros2 launch kuka_agilus_bridge kuka_rviz.launch.py use_sim:=true          # GUI + symulator + RViz
ros2 launch kuka_agilus_bridge kuka_rviz.launch.py                        # GUI + prawdziwy robot + RViz
ros2 launch kuka_agilus_bridge kuka_rviz.launch.py mode:=node use_sim:=true  # bez okna GUI
ros2 launch kuka_agilus_bridge kuka_rviz.launch.py mode:=preview          # sam model z suwakami osi
```

- `robot_state_publisher` liczy TF z `/joint_states` mostu i z `config/urdf/kr6_r900_sixx.urdf`.
- Pomarańczowe osie *TCP reported by robot* to `~/tcp_pose`, czyli `$POS_ACT` odesłane przez kontroler.
  Przy narzędziu 0 i bazie 0 muszą pokrywać się z ramką `flange` modelu. Na prawdziwym robocie to
  szybki test, czy model i kontroler się zgadzają.
- Zależności: `sudo apt install ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-rviz2 ros-$ROS_DISTRO-joint-state-publisher-gui`
  (albo `rosdep install --from-paths src -y --ignore-src`).

Przykłady ROS 2 (ruch z ROS jest domyślnie zablokowany):

```bash
ros2 topic echo /joint_states
ros2 service call /kuka_bridge/enable_motion std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /kuka_bridge/joint_command sensor_msgs/msg/JointState \
  "{position: [0.0, -1.5708, 1.5708, 0.0, 0.5, 0.0]}"
ros2 topic pub --once /kuka_bridge/override std_msgs/msg/Int32 "{data: 20}"
ros2 service call /kuka_bridge/abort std_srvs/srv/Trigger
ros2 topic echo /kuka_bridge/command_events
```

Pełna lista topików jest w `communication/ros2/include/kuka_bridge/kuka_bridge_node.hpp`.

## Bezpieczeństwo

- Limity prędkości są w dwóch miejscach: `config/kuka_bridge.yaml` (PC) i `kuka/Program/ros_bridge.dat` (robot).
- Przyciski ruchu w GUI są zablokowane, dopóki nie zaznaczysz *Arm motion commands*.
  Ruch z ROS wymaga `accept_motion_commands: true`.
- *Abort* (przycisk, Esc, `~/abort`) hamuje i czyści kolejkę, ale **nie zastępuje wyłącznika awaryjnego**.

## Ograniczenia i dalsze kroki

- **EKI nie jest czasu rzeczywistego.** Dokumentacja KUKA wprost wyklucza je do komunikacji
  cyklicznej w takcie kontrolera. Ten most nadaje się do ruchów punkt-punkt i odczytu stanu
  (~50 Hz). Do sterowania trajektorią w czasie rzeczywistym (ros2_control, MoveIt z płynnym
  wykonaniem) potrzebny jest **KUKA.RobotSensorInterface (RSI)**.
- Symulator ma kinematykę KR 6 R900 sixx (PTP kartezjański przez IK, LIN po prostej), ale nie
  uwzględnia TOOL_DATA/BASE_DATA (zawsze kołnierz w bazie robota) ani dynamiki.
- Model w RViz jest złożony z prostych brył. Zamiast niego można użyć oficjalnych siatek z pakietu
  `kuka_agilus_support` (`kuka_robot_descriptions`). Ma on jednak inne nazwy przegubów (`joint_1..6`)
  i własne konwencje, więc trzeba to zweryfikować przed podmianą.
- Możliwe rozszerzenia: akcja `FollowJointTrajectory` (sekwencja PTP z przybliżaniem),
  własne wiadomości ROS zamiast `std_msgs/String`, TF dla poz w innych układach, wizualizacja w RViz
  (URDF z `kuka_experimental` / `kuka_robot_descriptions`).

Pliki KRL i działanie na prawdziwym kontrolerze nie zostały jeszcze sprawdzone – pierwsze uruchomienie
w T1 z niskim override.
