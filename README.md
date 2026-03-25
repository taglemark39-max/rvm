# Reverse Vending Machine (RVM)

This project classifies inserted objects using:
- Photoelectric sensor
- Inductive sensor
- Load cell + HX711
- SG90 servo for sorting gate

Objective:
- Accept plastic bottles and aluminum cans
- Reject paper
- Give user incentives after each accepted item
- User chooses incentive type: WiFi time or charging-station time
- Bind incentives to user phone number so other users cannot steal rewards

Platform:
- ESP32

## Incentive Rules

| Object | Decision | Points | Equivalent Time |
|---|---|---:|---:|
| Plastic bottle | Accept | 5 | 5 minutes |
| Aluminum can | Accept | 10 | 10 minutes |
| Paper | Reject | 0 | 0 minutes |

By default in this starter, 1 point = 1 minute for both WiFi and charging.
You can change this ratio in firmware constants.

## Sensor Logic (Starter Rules)

The firmware combines all sensors to decide object type:

- Inductive = metal + valid can weight range -> Aluminum can
- Not metal + very light + short optical block -> Paper (reject)
- Not metal + heavier profile -> Plastic bottle

The exact thresholds must be calibrated with real sample objects.

## Control Flow

1. Detect object insertion from photoelectric sensor.
2. Read inductive state and load cell weight from HX711.
3. Classify object: plastic, aluminum, paper, or unknown.
4. Rotate SG90 gate:
	- Accept path for plastic/aluminum
	- Reject path for paper/unknown
5. Compute points and convert to incentive time.
6. Apply selected reward mode:
	- WiFi time grant
	- Charging relay ON for computed duration on an available slot

## ESP32 Captive Portal

The firmware now starts an ESP32 SoftAP captive portal.

Default AP credentials:
- SSID: `RVM-FreeWiFi`
- Password: `rvm12345`

Portal behavior:
- Any URL redirects to the portal page.
- Users can select reward mode (`wifi` or `charging`).
- User binds phone number before inserting items.
- Rewards are assigned to the bound phone.
- WiFi rewards are stored as phone-based credit minutes.
- User starts WiFi session using phone number.
- WiFi session auto-expires and is disconnected when time runs out.
- Charging station statuses are shown live.
- Charging reservation requires matching phone number to start session.

Phone policy in firmware:
- Phone: digits only, length 10 to 13
- Active phone binding timeout: 3 minutes
- Charging reservation timeout: 5 minutes
- WiFi session duration uses exact earned incentive minutes (no fixed cap)

Useful endpoints:
- `/` : Captive portal dashboard
- `/status` : JSON status for stations and mode
- `/bind?phone=09XXXXXXXXX` : bind collector identity
- `/clear_bind` : clear active bound collector
- `/select?mode=wifi` : select WiFi as reward mode
- `/select?mode=charging` : select charging as reward mode
- `/start_wifi?phone=09XXXXXXXXX` : start WiFi using earned minutes
- `/start_charge?slot=1&phone=09XXXXXXXXX` : start reserved slot

## 3 Charging Stations (Used/Available)

The system manages 3 charging stations with non-blocking timers:
- Station is first reserved to owner phone
- Station relay turns ON only after owner starts the session
- Auto turns OFF when time is finished
- Status per slot:
  - `AVAILABLE`
	- `RESERVED`
  - `IN_USE`
  - `OCCUPIED_NO_SESSION` (device present but no active reward)

Sample relay pins in firmware:
- Slot 1 relay: GPIO 14
- Slot 2 relay: GPIO 12
- Slot 3 relay: GPIO 13

Sample occupancy sense pins:
- Slot 1 sense: GPIO 34
- Slot 2 sense: GPIO 35
- Slot 3 sense: GPIO 39

If your occupancy sensor outputs inverted logic, update `isSlotPhysicallyOccupied()` in firmware.

## Firmware

Starter firmware file:
- firmware/rvm_controller.ino

What it already includes:
- Rule-based object classification
- Points and time computation
- Servo-based accept/reject routing
- ESP32 captive portal with phone wallet and status dashboard
- 3-slot charging station scheduler and status API
- Phone-number protected incentive ownership
- WiFi auto-expiry session manager

What you still need to wire and calibrate:
- HX711 scale factor and tare
- Real photoelectric block duration measurement
- Optional physical occupancy sensors for charging slots
- Integration to your real WiFi access control backend (if you want real internet vouchers)

## User Flow (Protected Incentives)

1. User opens captive portal and enters phone number.
2. User chooses reward mode (WiFi or charging).
3. User inserts object.
4. If object is accepted, reward is generated for that phone only.
5. WiFi reward: minutes are added to phone credit, then user claims and starts WiFi.
6. Charging reward: slot is reserved, then owner claims and starts charging with matching phone number.
7. When WiFi or charging time reaches 0, the session automatically stops.
8. To use again, user repeats: bind phone, insert items, earn incentives, then claim.

## Required Arduino Libraries (ESP32)

- `HX711`
- `ESP32Servo`

Core ESP32 libraries used:
- `WiFi.h`
- `WebServer.h`
- `DNSServer.h`

## Suggested Next Hardware Step

Start collecting calibration data from at least 20 samples per object type:
- weight (g)
- inductive status
- photo block duration (ms)

Then tune thresholds in firmware until false acceptance/rejection is low.