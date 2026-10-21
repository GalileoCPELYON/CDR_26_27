# Runner de CI auto-hébergé

La CI (`.github/workflows/ros.yml`) tourne sur **un seul runner x64**, une VM
Proxmox de l'équipe, un job à la fois (ADR-056). Cette page décrit la machine,
son provisionnement et son exploitation ; l'état des suites vit dans
[`status.md`](../project/status.md).

## La machine

| | |
|---|---|
| Hôte | Proxmox VE `pve7` (192.168.1.107), Xeon E5-2650 v2 (8 cœurs, 16 threads), 40 Go |
| VM | `106` `Runner-github` (192.168.1.24), Debian 13, 12 vCPU, 32 Go, disque 64 Go |
| Runner | service `actions.runner.GalileoCPELYON-CDR_26_27.runnerGithub`, utilisateur `runner`, persistant, étiquettes `self-hosted`, `Linux`, `X64` |

Réglages Proxmox de la VM, tous nécessaires :

- `cpu: host` : sans lui (`x86-64-v2-AES`, le défaut), la VM n'a pas l'AVX et
  Gazebo, DART et llvmpipe ralentissent ;
- `scsi0: …,cache=writeback,iothread=1,discard=on,ssd=1` : `writeback` laisse
  la RAM de l'hôte absorber les écritures du disque dur (les flush de la VM
  restent honorés) ; `discard` rend au pool thin les blocs que la VM libère
  (`fstrim.timer`, actif) ;
- la partition racine occupe tout le disque, swap en fichier (`/swapfile`).

Le runner est **persistant** : il garde le cache Docker d'un job à l'autre, si
bien que l'image de CI (≈ 6 Go) n'est reconstruite que lorsque
`.devcontainer/` change. Une VM éphémère restaurée après chaque job la
reconstruirait à chaque fois.

## Ce que fait le workflow

- **Déclencheurs** : push sur `main`, pull request, ou à la main
  (`workflow_dispatch`), seulement si `software/`, `.devcontainer/` ou le
  workflow changent. Un commit de CAO ou de documentation ne lance rien.
- **`Quality`** : image, `rosdep check`, build, tests hors Gazebo.
- **`Firmware`** : image du firmware (`.devcontainer/firmware/`, sans ROS),
  tests PC de la carte moteurs sous ASan/UBSan, compilation croisée du
  binaire STM32, puis ce binaire sous Renode. Lancé avec l'UID du runner.
- **`Gazebo acceptance`** : build, puis toute la suite d'acceptance, sur le
  firmware de la carte moteurs dans Gazebo (ADR-054, ADR-057).
- **Image** : `docker build` sur le cache du démon, avec l'UID du runner, pour
  que rien de ce que le conteneur écrit dans le workspace n'appartienne à
  root.
- **Conteneurs** : `--init` (un job annulé arrête son conteneur), étiquette
  `galileo.ci` (les hooks suppriment tout survivant).
- **Délais** : chaque acceptance a le sien dans
  `galileo_sim_bringup/CMakeLists.txt` ; celui du job n'est qu'un filet.
- **Rapports** : résultat des tests dans le résumé du run, journaux et
  résultats en artefact, gardés 14 jours.
- **Actions** épinglées par commit ; Dependabot propose leurs mises à jour une
  fois par mois.

## Provisionnement

Tout ce que la VM doit avoir au-delà d'un Debian, de Docker et du runner
enregistré vient de `software/tools/ci_runner/` :

| Fichier | Rôle |
|---|---|
| `setup.sh` | idempotent, en root : une seule source apt Docker, horloge synchronisée (`systemd-timesyncd`), pas d'émulation QEMU, `daemon.json`, hooks, redémarrage du runner |
| `daemon.json` | journaux bornés ; cache de build borné à 25 Go, 15 Go toujours libres |
| `job_started.sh` | avant chaque job : supprime les conteneurs `galileo.ci` d'un job précédent |
| `job_completed.sh` | après chaque job, même annulé : idem, puis supprime les images détaguées |

Après une modification de ce dossier, depuis le dépôt, sur une machine qui
atteint la VM, **quand aucun job ne tourne** :

```bash
scp -r software/tools/ci_runner runner@192.168.1.24:/tmp/
ssh -t runner@192.168.1.24 sudo /tmp/ci_runner/setup.sh
```

## Exploitation

| Symptôme | Où regarder |
|---|---|
| Jobs « Queued » sans fin | runner hors ligne : `journalctl -u 'actions.runner.*' -n 50` ; disque plein : `df -h /`, `docker system df` |
| Jobs « Queued » alors que le runner est en ligne | job fantôme : le runner exécute encore un job que GitHub a déjà annulé, faute d'avoir reçu l'annulation (dernier « Running job » de `journalctl -u 'actions.runner.*'` sans « completed », ce job « cancelled » côté GitHub) ; `sudo systemctl restart 'actions.runner.*'` |
| Jobs « Queued » alors que le runner est en ligne et inactif | connexion au broker pendue : le dernier job est « completed », mais dans le plus récent `~runner/actions-runner/_diag/Runner_*.log`, la requête `broker.actions.githubusercontent.com/message` reste sans réponse depuis sa fin, puis finit en `timed out` et « Back off » bien après les 100 s prévues (vu le 21 octobre 2026 : 50 min) ; `sudo systemctl restart 'actions.runner.*'`, le job en attente part dans les secondes qui suivent |
| Checkout en `EACCES` | fichiers root dans `_work` laissés par une ancienne version du workflow : `sudo rm -rf ~runner/actions-runner/_work/CDR_26_27` |
| Acceptance qui échoue sur un motif de fraîcheur (« odometry age », « safety permit expired ») | un autre processus charge la machine : `docker ps`, `uptime` ; voir la limite « machine chargée » de `status.md` |

Le cache de build se purge sans risque (`docker builder prune -af`) : le job
suivant reconstruit l'image.

## Limites

- **Un disque dur 2,5″ à 5 400 tr/min** porte l'hôte et la VM : construction
  de l'image et build colcon sont limités par lui. Un SSD est l'amélioration
  la plus rentable.
- **Un job à la fois** : un push qui touche le workspace occupe le runner
  pendant les trois jobs, en série.
- **Rien sur ce runner ne prouve le Pi** : ni arm64, ni mémoire, ni temps
  réel, ni bus CAN (ADR-056).
