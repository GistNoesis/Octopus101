# Bras SO-101 — manuel d'utilisation

La manette PS3 pilote le bras. Ce manuel décrit chaque commande, les trois modes de conduite, les deux
façons d'enregistrer un mouvement, et le lien radio entre deux bras.

Tout ceci est écrit d'après le micrologiciel qui part en production, dans `arduino/esp32robot/`.

---

## 1. Avant de bouger quoi que ce soit

| | |
|---|---|
| Alimentation | le bras et la manette sont séparés |
| Manette | appuyez sur **PS** pour la réveiller ; les quatre voyelles disent laquelle est en main |
| Couple | **□** l'allume et l'éteint. Couple éteint, le bras est mou et se déplace à la main |

**Commencez couple éteint** si vous allez déplacer le bras à la main. Allumez-le avec **□** et les servos
tiennent là où le bras se trouve *à cet instant* — le micrologiciel adopte la pose courante dans les deux
couches de commande, donc le bras ne revient pas brusquement là où on lui avait dit d'être.

---

## 2. Les trois modes

**SELECT** les parcourt. Le mode est écrit dans le journal série à chaque changement.

### Mode 1 — Direct (`012345`)

Chaque articulation est commandée par une commande, et rien n'est résolu. C'est le mode du calibrage et du
déplacement d'une articulation à la fois.

| Commande | Articulation | Sens |
|---|---|---|
| Stick gauche **X** | articulation 1 | + |
| Stick gauche **Y** | articulation 2 | + |
| Stick droit **X** | articulation 3 | + |
| Stick droit **Y** | articulation 4 | + |
| **L1 / L2** | articulation 5 | L2 monte, L1 descend |
| **R1 / R2** | pince | R1 ferme, R2 ouvre |

L'articulation 5 est trois fois plus rapide qu'auparavant. La mise à l'échelle porte sur la *vitesse* et non
sur l'*entrée*, donc la limite d'effort est inchangée — multiplier l'entrée aurait élevé le plafond de couple
en même temps que la vitesse.

### Mode 2 — IK XYZ34

Les sticks et les gâchettes déplacent l'**extrémité** en coordonnées cartésiennes. Le micrologiciel résout
les articulations à chaque cycle, donc vous commandez une position et le bras calcule comment y aller.

| Commande | Ce qui bouge |
|---|---|
| Stick gauche **X** | l'extrémité en **x** |
| Stick gauche **Y** | l'extrémité en **y** (pousser vers l'avant la déplace d'un sens) |
| **L1 / L2** | la **hauteur** — L1 monte, L2 descend |
| Stick droit **Y** | l'angle de poignet **a3** |
| Stick droit **X** | l'angle de poignet **a4** |
| **R1 / R2** | la pince |

### Mode 3 — IK ThetaRZ34

La même chose, mais l'étendue est décrite de façon **polaire** : azimut et rayon au lieu de x et y. C'est le
mode pour balayer le bras autour de la base.

| Commande | Ce qui bouge |
|---|---|
| Stick gauche **X** | l'**azimut** (inversé) |
| Stick gauche **Y** | l'**étendue** — pousser vers l'avant la *réduit* |
| **L1 / L2** | la **hauteur** |
| Stick droit **Y** | l'angle de poignet **a3** |
| Stick droit **X** | l'angle de poignet **a4** |
| **R1 / R2** | la pince |

**Chaque position proposée est vérifiée contre l'hémisphère atteignable.** Un déplacement qui mettrait
l'extrémité derrière la base, ou sous la table, est refusé plutôt que résolu pour un jeu d'articulations qui
ne l'atteindrait pas.

---

## 3. Chaque bouton

| Bouton | Ce qu'il fait |
|---|---|
| **SELECT** | change le mode de conduite |
| **△** (triangle) | **mise à zéro** — le bras revient à sa pose de repos, un rayon de sécurité par cycle |
| **□** (carré) | **couple** — marche ou arrêt |
| **✗** (croix) | **réinitialiser la cible** — la position souhaitée devient là où l'extrémité se trouve. À utiliser après avoir déplacé le bras à la main, ou après être passé en mode IK |
| **○** (rond) | **enregistrer** — voir plus bas |
| **START** | **lire** — voir plus bas |
| **dpad ↑** | la radio : **ce bras émet** sa pose vers un autre bras |
| **dpad ↓** | la radio : **ce bras écoute** et suit ce qui arrive |

Les deux boutons des modes IK méritent d'être connus ensemble : **✗** recale la cible là où le bras est, et
**△** le renvoie chez lui.

---

## 4. Enregistrer un mouvement — « la vidéo »

Un seul mouvement tient en RAM. Il n'y a pas de fichier, et rien ne survit à une coupure.

| Étape | Commande | Ce qui se passe |
|---|---|---|
| 1 | **○** | l'enregistrement commence. Le journal dit s'il capture la pose *commandée* (couple actif) ou la pose *mesurée* (couple inactif) |
| 2 | déplacez le bras | jusqu'à **750 poses**, prises **vingt-cinq fois par seconde** — **trente secondes** |
| 3 | **○** | l'enregistrement s'arrête ; le journal donne le compte et la durée |

Appuyer sur **○** pendant une lecture est refusé et la manette vibre.

### Le lire

| Appui | Ce qui se passe |
|---|---|
| **START** (1er) | le bras va à la **première pose** et y attend |
| — | s'il ne l'atteint pas — **plus de 0,3 rad d'écart** — il abandonne, vibre, et la manette reprend |
| **START** (2e) | la lecture commence |
| **START** pendant la lecture | la lecture s'arrête et **la manette reprend le bras**, d'où le bras se trouve. La place dans le mouvement est gardée |
| **START** encore, manette intacte | la lecture **reprend là où elle s'était arrêtée** |
| **START** après avoir bougé la manette | le mouvement est **abandonné** ; le **START** suivant retourne à sa première pose |
| **tenir START 1 s** | **la boucle bascule** — activée si elle était éteinte, éteinte si elle était activée |
| fin du mouvement | la manette reprend, d'où le bras se trouve |

La pose est enregistrée comme un **compte servo**, qui est la précision que le matériel accepte réellement —
la même conversion que chaque commande traverse. C'est ce qui fait tenir trente secondes dans la mémoire de
la carte.

---

## 5. Une séquence de poses

Une autre façon d'apprendre au bras, celle qui convient au travail lent : au lieu d'enregistrer le
mouvement, vous enregistrez des **places et des pauses**.

### Entrer dans le mode

**Appuyez sur ○ et maintenez-le, puis appuyez sur START avant de relâcher ○.**

L'accord est la seule façon de le dire, parce que START seul signifie déjà *lire*. Entrer dans le mode annule
tout enregistrement vidéo en cours.

### Enregistrer

| Action | Effet |
|---|---|
| déplacez le bras quelque part | |
| **appuyez sur ○** | la pose où le bras se trouve est capturée |
| **maintenez ○** | la durée du maintien est la **pause** pendant laquelle le bras gardera cette pose |
| **relâchez ○** | la pose est close et comptée |
| recommencez | jusqu'à **cinquante poses**, chacune tenue jusqu'à **soixante secondes** |
| **START** | quitte le mode ; le journal dit combien de poses ont été gardées |

### Le lire

**START** lit la séquence. Pour chaque pose le bras **y va d'abord**, et ce n'est qu'une fois qu'il a cessé de
progresser que la pause commence. Une pose qu'il ne peut pas atteindre — **plus de 0,2 rad d'écart** — est
refusée : la manette vibre et le bras est rendu, parce que continuer d'ailleurs exécuterait le reste de la
séquence depuis une place que personne n'a enregistrée.

**START** pendant la lecture rend le bras. **Tenez START une seconde** bascule la boucle, et la boucle vaut
ici aussi — la séquence recommence depuis sa première pose.

---

## 6. Deux bras sur wifi

Un bras **émet**, l'autre **miroite**. Le même micrologiciel tourne sur les deux ; le dpad choisit.

| | |
|---|---|
| **dpad ↑** | ce bras **émet**. Il rejoint le réseau et commence à émettre dès qu'un bras écoute apparaît. L'appuyer quand un réseau est levé mais qu'aucun bras n'écoute est **refusé**, et la manette vibre |
| **dpad ↓** | ce bras **écoute**. Le couple est allumé et le bras est tenu à sa pose courante jusqu'à ce que quelque chose arrive pour le bouger |

- **Le réseau n'est pas créé au démarrage.** La première pression sur ↑ ou ↓ le met en place, et cette
  pression est la seule chose qui le fait. (Un drapeau `StartWifiOnBoot` dans le code rétablit l'ancien
  comportement.)
- Le lien tourne à **100 Hz**, **sans réessai ni acquittement** : une pose qui manque est simplement remplacée
  par la suivante dix centièmes de seconde plus tard.
- Ce qui est envoyé est la pose **commandée** quand le couple est actif et la pose **mesurée** quand il est
  inactif.
- Une pose qui cesse d'arriver est **tenue**, pas abandonnée — revenir à la manette ferait obéir à un
  opérateur qui a rendu le contrôle un bras téléopéré.
- Le rôle est mémorisé en flash, donc redémarrer un bras le rend tel qu'il était.

### Éteignez les manettes — le lien devient trois fois meilleur

**La manette et le wifi partagent le même composant radio.** Ce ne sont pas deux composants sur la carte ;
c'est un seul qui prend son tour, et c'est pourquoi le lien et la manette se font concurrence.

Mesuré sur les deux bras, même pièce, même distance :

| Ce qui est allumé | Temps entre deux poses qui arrivent |
|---|---|
| les deux manettes allumées | 60 ms |
| les deux manettes éteintes | **20 ms** |

Donc quand vous téléopérez — un bras émet, l'autre miroite — **éteignez les manettes**. Le bras qui écoute n'en a
pas besoin ; le bras qui émet peut être commandé par l'air. Le micrologiciel endort déjà la manette tout
seul quand aucune n'est en main, mais une manette allumée et oisive est quand même dans la pièce, et son composant
radio aussi.

C'est aussi pourquoi le réseau n'est pas créé au démarrage : un composant qui ne fait rien est quand même un composant
qui se partage.

---

## 7. Sécurité

**Limites articulaires** (radians, depuis le zéro du bras) :

| Articulation | Minimum | Maximum |
|---|---|---|
| 1 | −1,920 | +1,920 |
| 2 | −1,745 | +1,745 |
| 3 | −1,690 | +1,690 |
| 4 | −1,658 | +1,658 |
| 5 | −2,744 | +2,841 |
| pince | −0,175 | +1,745 |

**La sphère de sécurité.** Toute commande passe par un seul endroit avant d'atteindre les servos. Les cinq
articulations sont traitées comme un vecteur unique et raccourcies **radialement** — la direction du
déplacement est gardée et seule sa longueur est coupée — jusqu'à un rayon de **0,5 rad** ; la pince à
**0,1 rad**. Mettre à l'échelle le vecteur entier plutôt que borner chaque articulation garde la forme du
mouvement au lieu de la tordre angle par angle.

**La mise à zéro n'est pas une seule commande.** Le bras est promené chez lui un rayon par cycle, donc une
carte qui s'arrête à mi-chemin a bougé d'au plus un rayon plutôt que fait bouger les six articulations d'un
coup.

---

## 8. Ce que dit le journal

| Ligne | Signification |
|---|---|
| `[SELECT] → Direct mode (012345)` | le mode a changé |
| `[X] Desired target reset to current tip` | la cible a été recalée là où le bras est |
| `[□] Torque ON / OFF` | les servos tiennent, ou sont libres |
| `[△] Homing` | retour chez lui |
| `[O] recording — the commanded pose…` | la vidéo est capturée |
| `[O] recorded 750 poses (30.0 s)` | la capture est finie |
| `[O] at the first pose — pressing START plays it` | le bras est arrivé |
| `[O] cannot reach the first pose — 0.42 rad off` | ce n'est pas le cas ; la manette reprend |
| `[START] stopped at 50 of 750 — the pad has the arm` | la lecture a été interrompue |
| `[START] held — looping on / off` | la boucle a basculé |
| `[SEQ] pose 3 taken` | une pose de séquence a été capturée |
| `[SEQ] pose 3 kept — 800 ms in it` | la pause a été enregistrée avec elle |
| `[SEQ] pose 2 not reached — 2.86 rad off` | la séquence a été abandonnée |
| `[link] UP: joining…` / `[link] DOWN: receptive` | la radio a changé de rôle |

---

## 9. Chiffres qui valent la peine d'être connus

| | |
|---|---|
| boucle de contrôle | 100 Hz |
| boucle radio | 100 Hz, sans réessai ni acquittement |
| morte sur chaque commande | 20 unités brutes — un stick laissé seul ne commande rien |
| vidéo | 750 poses, 25 par seconde, 30 s, en RAM |
| séquence | 50 poses, jusqu'à 60 s chacune, en RAM |
| première pose d'une vidéo | doit être atteinte à moins 0,3 rad |
| chaque pose d'une séquence | doit être atteinte à moins 0,2 rad |
| rayon de sécurité | 0,5 rad sur les cinq articulations, 0,1 rad sur la pince |

Rien d'enregistré ne survit à une coupure. Si un mouvement vaut la peine d'être gardé, gardez-le quelque part
qui le garde.