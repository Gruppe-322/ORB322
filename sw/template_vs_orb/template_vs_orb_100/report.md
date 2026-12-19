# Template matching vs ORB

Kørt 2026-11-06T09:55:51+00:00 på 100 identiske rotationer af samme scene og målområde.

ORB's gennemsnitlige detektionstid var **31,8 gange lavere** end template matching.

| Måling | Template matching | ORB |
|---|---:|---:|
| Forsøg | 100 | 100 |
| Fuldt synlige targets | 100 | 100 |
| Korrekt lokalisering, alle forsøg (%) | 100,0 | 97,0 |
| Korrekt lokalisering, synlige targets (%) | 100,0 | 97,0 |
| Position + vinkel inden for tolerancer, synlige targets (%) | 100,0 | 88,0 |
| Gns. overlap / IoU, synlige targets | 0,679 | 0,860 |
| Gns. centrumfejl ved korrekt lokalisering (px) | 0,39 | 2,27 |
| P95 centrumfejl ved korrekt lokalisering (px) | 0,67 | 6,51 |
| Gns. vinkelfejl ved korrekt lokalisering (grader) | 1,30 | 1,71 |
| P95 vinkelfejl ved korrekt lokalisering (grader) | 2,34 | 3,64 |
| Antal observationer for fejlmål | 100 | 97 |
| Gns. detektionstid, alle forsøg (ms) | 537,30 | 16,92 |
| Median detektionstid, alle forsøg (ms) | 531,66 | 16,87 |
| P95 detektionstid, alle forsøg (ms) | 573,47 | 18,59 |
| Detektioner/s ud fra gennemsnitstid | 1,86 | 59,11 |
| Ikke fundet | 0 | 0 |
| Forkert lokalisering | 0 | 3 |
| Target uden for billedet | 0 | 0 |

![Sammenligning](comparison.png)

## Målemetode

- Fælles scene: `orb/denmark.png`; template: `orb/egeholm.png`.
- Skala: 0.15; scene: [1229, 828] px; template: [71, 48] px.
- Template-metode: `TM_SQDIFF`, 72 forberedte rotationer med 5 graders mellemrum.
- Seed: 0; 3 opvarmningsforsøg pr. metode, som ikke indgår i resultaterne.
- OpenCV 5.0.0; 1 OpenCV-tråd(e). Metoderne kører sekventielt, og rækkefølgen skifter for hvert billede.
- Korrekt lokalisering kræver en gyldig konveks polygon, der indeholder det kendte centrum, og IoU ≥ 0.5.
- Position + vinkel kræver desuden centrumfejl ≤ 5 skalerede pixels og cirkulær vinkelfejl ≤ 5 grader.
- Centrum- og vinkelfejl beregnes kun for korrekt lokaliserede targets. Mislykkede forsøg tæller med i succesrate og køretid; manglende detektion har IoU 0.
- IoU og rater for synlige targets udelader OUT_OF_FRAME. Den samlede succesrate medregner disse som ikke beståede.
- P95 er 95-percentilen. Detektioner/s er 1 divideret med gennemsnitlig detektionstid og omfatter kun detektoren.
- Tid omfatter hele detect-kaldet. Indlæsning, skalering, billedrotation, template-forberedelse, validering og eksport ligger uden for målingen.
- ORB-vinkel udledes fra første kant i det fundne polygon; template-vinkel er den valgte rotationsbanks vinkel.

## Afgrænsning

Dette er en rotationstest på én kendt scene. Den måler ikke robusthed over for nye scener, lysændringer, støj, perspektiv eller ændret højde. Template-banken bruger også omgivende pixels fra originalscenen; ORB bruger den faste template. Resultaterne gælder de eksisterende implementeringer og dette datasæt.

Template matching returnerer et akseparallelt crop-rektangel, mens ORB returnerer det transformerede template-polygon. IoU påvirkes derfor også af forskellig regiongeometri. Centrum- og vinkelfejl supplerer overlapmålet; hjørnefejl sammenlignes ikke direkte. Fejlmål for succesfulde forsøg skal læses sammen med succesraten.

Køretider gælder denne computer og OpenCV-konfiguration. De er ikke målinger af ZedBoard eller en fuld kamerapipeline. Ét gennemløb giver ikke et usikkerhedsinterval for køretiden.

## Filer

- `summary.csv`: én række pr. metode, egnet til regneark.
- `trials.csv`: én række pr. metode og billede, inklusive fejl.
- `results.json`: resultater og konfiguration, versionsnumre samt SHA-256 af input og benchmarkkode.
- `comparison.png`: figur til rapport eller præsentation.

Genkørsel med samme indstillinger fra projektroden:

```powershell
python compare.py --runs 100 --warmup 3 --seed 0 --scale 0.15 --threads 1 --method TM_SQDIFF --min-iou 0.5 --max-center-error 5 --max-angle-error 5 --scene 'orb/denmark.png' --template 'orb/egeholm.png'
```
