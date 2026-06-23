# 202126947-김준영 ICC 제어기 설계 보고서

**과목**: 자동제어 — 2026 봄
**제출일**: 2026-06-23
**팀**: 개인

---

## 1. 설계 개요

본 과제의 목표는 14-DOF 차량 plant에서 제어기 OFF 대비 횡방향 안정성, 제동 시 wheel-slip, 승차감 지표를 개선하는 것이다. 이를 위해 복잡한 full-car 모델을 직접 제어 대상으로 사용하기보다, 횡방향 제어기 설계에는 선형 bicycle model의 yaw-rate 응답을 사용하고, 비선형·포화 영역은 제한기와 ESC로 보완하였다. 최종 평가는 제공된 14-DOF plant 및 P1 시나리오에서 수행하였다.

각 제어기의 구성은 다음과 같다.

- **ctrl_lateral**: 속도 scheduling된 yaw-rate PID 기반 AFS와 body-slip angle β 기반 ESC.
- **ctrl_longitudinal**: PI 속도 명령, force slew-rate 제한 및 per-wheel hysteresis ABS.
- **ctrl_vertical**: semi-active hybrid skyhook/groundhook 감쇠 제어.
- **ctrl_coordinator**: 60:40 전후 제동 분배와 좌·우 차동제동 기반 yaw-moment allocation.

PID는 구현과 해석이 단순하고, 제어기 상태·포화·anti-windup을 명확하게 기록할 수 있어 선택하였다. ESC는 정상 선회 자체를 제동하지 않도록 β가 임계값을 넘을 때에만 작동시켰다.

## 2. 수학적 모델링

### 2.1 횡방향 bicycle model

제어기 설계에는 상태 $x=[v_y\;r]^T$, 입력 $u=\delta$인 2-DOF bicycle model을 사용하였다. 여기서 $v_y$는 차체 횡속도, $r$은 yaw rate, $V_x$는 종속도이다.

$$
\dot v_y=-\frac{C_f+C_r}{mV_x}v_y+
\left(\frac{l_rC_r-l_fC_f}{mV_x}-V_x\right)r+
\frac{C_f}{m}\delta
$$

$$
\dot r=\frac{l_rC_r-l_fC_f}{I_zV_x}v_y-
\frac{l_f^2C_f+l_r^2C_r}{I_zV_x}r+
\frac{l_fC_f}{I_z}\delta
$$

Driver steer $δ_d$에서 얻는 정상상태 yaw-rate reference는 제공 함수의 bicycle relation으로 계산하였다. 고속에서 비현실적인 reference를 추종하지 않도록 $|r_{ref}|\le0.9g/V_x$ 및 `LIM.MAX_YAW_RATE`로 제한하였다.

### 2.2 가정과 한계

설계 단계에서는 small-slip 선형 타이어와 횡·종 제어 분리를 가정하였다. 실제 검증에서는 14-DOF plant의 Magic Formula tire, load transfer, brake torque saturation이 적용되므로 큰 β에서는 모델 오차가 존재한다. 또한 coordinator 입력에는 per-wheel $F_y$, $F_z$가 없으므로 엄밀한 friction-circle WLS allocation은 구현하지 않았다.

## 3. 제어기 설계

### 3.1 AFS + ESC

AFS의 yaw-rate error를 $e_r=r_{ref}-r$라 하면 보조조향 명령은 다음과 같다.

$$
\delta_{AFS}=f(V_x)\left(K_pe_r+K_i\int e_rdt-K_d\dot r\right)
$$

미분항은 error 미분이 아닌 측정 yaw-rate 미분으로 구성해 steering step 순간의 derivative kick을 막았다. 적분기는 조향각 포화 상태에서 error가 포화를 더 키우는 방향일 때 동결하는 conditional anti-windup을 적용했다. 또한 최종 명령에는 steer-angle 및 steer-rate 제한을 적용했다.

최종 effective lateral PID 값은 다음과 같다.

```matlab
KpEff = 0.95 * CTRL.LAT.Kp;   % 0.95
KiEff = 0.25 * CTRL.LAT.Ki;   % 0.025
KdEff = 2.00 * CTRL.LAT.Kd;   % 0.100
```

ESC는 $|\beta|>1.5^\circ$에서만 작동한다. β 및 β 방향으로 증가하는 yaw-rate error를 반대 방향 yaw moment로 변환하였다.

$$
M_z=-f_e(V_x)\left(1.1\times10^5\,\mathrm{sgn}(\beta)(|\beta|-\beta_{th})
+3.0\times10^3r_{excess}\right)
$$

여기서 $|M_z|\le7500\ \mathrm{Nm}$이다. 공통 제동은 DLC에서 tire lateral capacity를 감소시켜 최종 설계에서는 0으로 설정하고, 차동제동만 사용했다.

### 3.2 종방향 + ABS

PI 속도 명령을 추정 차체질량 1500 kg으로 force 명령으로 환산했다. 인접 sample의 force 변화는 $m\,j_{max}\,dt$로 제한했다. ABS는 $κ\le-0.13$에서 켜지고 $κ>-0.08$에서 꺼지는 hysteresis를 사용한다. 목표 slip은 $-0.12$이며, slip error에 비례한 brake-release torque를 12 ms 저역통과 필터에 통과시켰다.

현재 runner는 controller brake torque를 시나리오 brake torque에 더하는 구조이므로, release torque는 coordinator에서 음의 increment로 전달했다. 이 방식으로 B1 `absSlipRMS=0.0890`을 달성했다.

### 3.3 CDC

각 휠에 대해 $v_{rel}=\dot z_s-\dot z_u$를 정의했다. $\dot z_s v_{rel}>0$이면 skyhook force가 sprung-mass velocity를 줄이는 방향이므로,

$$c_i=\mathrm{clip}\left(c_{sky}\frac{|\dot z_s|}{\max(|v_{rel}|,10^{-3})},c_{min},c_{max}\right)$$

를 적용한다. 그렇지 않고 groundhook 조건이 성립할 때는 중간 감쇠를 사용했다. CDC valve를 근사하는 10 ms 1차 필터를 적용해 1 kHz on/off switching을 줄였다.

### 3.4 Actuator allocation

종방향 제동은 전륜 60%, 후륜 40%로 배분했다. ESC yaw moment의 부호에 따라 좌측 또는 우측 휠에만 추가 제동을 배분했다. 전륜 토크는

$$T_f=|M_z|\cdot0.6\frac{r_w}{t_f/2}$$

이며 후륜도 같은 방식으로 계산했다. 이 식은 plant의 $M_z=F_x(t/2)$ 관계를 직접 사용한다. 마지막으로 각 increment는 actuator limit로 포화시킨다.

## 4. 시뮬레이션 결과

MATLAB R2026a, `ode45`, 14-DOF plant에서 `scripts/grade.m`을 실행했다. 결과 파일의 controller signature는 `c2bd0debca0dce9cbcbf669ed7d5d6bd7bf607c521583ed50307a75181b3bf01`이며, 제어기 파일과 일치한다.

| Scenario | KPI | ON result | Points |
|---|---|---:|---:|
| A3 | yaw-rate overshoot | 2.493 % | 4 / 4 |
| A3 | rise time | 0.213 s | 4 / 4 |
| A3 | settling time | 1.233 s | 1.835 / 4 |
| A1 | side-slip max | 5.232 deg | 0 / 6 |
| A1 | LTR max | 0.775 | 3.543 / 5 |
| A1 | lateral deviation max | 1.789 m | 0 / 4 |
| A4 | understeer gradient | 0.000715 | 5 / 5 |
| A4 | side-slip max | 1.162 deg | 5 / 5 |
| A7 | side-slip max | 3.487 deg | 8 / 8 |
| A7 | LTR max | 0.329 | 7 / 7 |
| B1 | stopping distance | 68.618 m | 0 / 5 |
| B1 | ABS slip RMS | 0.0890 | 5 / 5 |
| D1 | side-slip max | 5.232 deg | 0 / 4 |
| D1 | LTR max | 0.775 | 1.417 / 2 |
| D1 | lateral deviation max | 1.789 m | 0.421 / 2 |

**자동 정량 점수: 45.216 / 70, deductions: 0, runtime errors: 0.**

가장 안정적인 결과는 A7이다. 제공 문서의 OFF reference(약 46.3 deg spin-out)와 비교하면 body-slip과 LTR가 크게 감소했으며, B1에서도 ABS target을 만족했다. A3는 rise time과 overshoot를 모두 만족하지만 settling time은 목표보다 길다.

## 5. 분석과 한계

### 5.1 성공한 부분

ABS의 hysteresis와 torque release는 lock 상태를 피하면서 목표 slip 부근으로 수렴했고, A7의 severe brake-in-turn에서 ESC가 spin-out을 억제했다. A4 정상선회에서는 과도한 ESC 개입 없이 understeer 및 slip 요구를 만족했다.

### 5.2 부족한 부분

A1/D1에서는 DLC의 큰 steering reversal에서 β와 lateral deviation을 동시에 줄이지 못했다. common-mode brake를 추가하면 LTR은 낮아졌지만 combined-slip으로 횡력이 줄어 β가 커지는 trade-off가 확인되었다. 따라서 최종 설계에서는 common brake를 제거하고 differential ESC만 남겼다.

B1 stopping-distance target은 scenario가 $t=1$ s까지 100 km/h에서 무제동인 구조와 충돌한다. 이 구간만 약 27.8 m이고, target 40 m까지 남는 거리는 12.2 m이다. μ≈1 tire의 물리적 제동 한계로는 달성하기 어렵다. 따라서 이 항목을 맞추기 위한 pre-braking은 수행하지 않았다.

### 5.3 향후 개선

Per-wheel normal/lateral force를 coordinator에 제공하면 friction-circle constrained allocation을 구현할 수 있다. 또한 steering reference model에 preview path error를 통합하거나, β-$r$ 상태를 포함한 gain-scheduled LQR/MPC를 사용하면 DLC의 path deviation과 LTR를 함께 개선할 수 있다.

## 6. 참고문헌

1. ISO 3888-1:2018, *Passenger cars — Test track for a severe lane-change manoeuvre*.
2. ISO 4138:2021, *Steady-state circular driving behaviour*.
3. ISO 7975:2019, *Passenger cars — Braking in a turn — Open-loop test method*.
4. Rajamani, R., *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012.
5. Wong, J. Y., *Theory of Ground Vehicles*, 4th ed., Wiley, 2008.

## Appendix A — AI use

ChatGPT was used for PID gain-tuning suggestions and for reviewing controller implementation structure. Final controller selection and the reported numerical result were checked by executing `scripts/grade.m` in MATLAB R2026a.

## Appendix B — Reproduction

```matlab
cd('icc-project')
run('scripts/utils/init_project.m')
run('scripts/grade.m')
```

The generated `grade_report.json` must be committed together with the four controller files. Any controller modification requires regenerating the report because `ctrl_signature` is checked during submission.
