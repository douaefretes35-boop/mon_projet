/* ===========================================================================
 * PROJET INDUSTRIEL — SYSTEME DE COLLISION POUR ESSAIM AUTONOME (UAV)
 * Module : Detection des deux drones les plus proches en 3D
 * Algorithme : Divide & Conquer — O(n log n) — N = 10 000
 * Contrainte : ARITHMETIQUE DES POINTEURS UNIQUEMENT (aucun crochet [])
 * Auteur : Ingenieur Systeme — Module de Securite Essaim
 * Date   : 2026
 * =========================================================================== */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <string.h>
#include <time.h>

/* --- Constantes de configuration --- */
#define NB_DRONES         10000
#define ESPACE_MIN_METRES  0.5f
#define BORDURE_X_MIN   -500.0f
#define BORDURE_X_MAX    500.0f
#define BORDURE_Y_MIN   -500.0f
#define BORDURE_Y_MAX    500.0f
#define BORDURE_Z_MIN      0.0f
#define BORDURE_Z_MAX    300.0f

/* --- Structure Drone (16 octets, alignement 4) --- */
struct Drone {
    int   id;
    float x;
    float y;
    float z;
};

/* --- Resultat : paire la plus proche --- */
struct ResultatCollision {
    struct Drone *d1;
    struct Drone *d2;
    float         dist;
};

/* --- Prototypes --- */
struct Drone            *allouerEntrepot(int n);
void                     initialiserEssaim(struct Drone *entrepot, int n);
float                    distanceEuclidienne3D(const struct Drone *a, const struct Drone *b);
struct ResultatCollision chercherPlusProche(struct Drone *debut, int n);
struct ResultatCollision recursifPlusProche(struct Drone **Px, struct Drone **Py, int n);
struct ResultatCollision minResultat(struct ResultatCollision a, struct ResultatCollision b);
float                    distanceStrip(struct Drone **strip, int tailleStrip, float delta,
                                       struct Drone **outA, struct Drone **outB);
void                     filtrerStrip(struct Drone **Py, int n, float midX, float delta,
                                      struct Drone **strip, int *outTaille);
void                     afficherResultat(struct ResultatCollision res);
void                     libererEntrepot(struct Drone *entrepot);

static int comparerX(const void *a, const void *b);
static int comparerY(const void *a, const void *b);
static struct Drone **construireTableauPointeursX(struct Drone *debut, int n);
static struct Drone **construireTableauPointeursY(struct Drone *debut, int n);

/* --- main --- */
int main(void) {
    struct Drone *entrepot = NULL;
    struct ResultatCollision resultat;

    printf("=============================================================\n");
    printf(" SYSTEME DE COLLISION — ESSAIM AUTONOME UAV\n");
    printf("=============================================================\n\n");

    /* PHASE 1 : Allocation */
    printf("[PHASE 1] Allocation de l'entrepot memoire (%d drones)...\n", NB_DRONES);
    entrepot = allouerEntrepot(NB_DRONES);
    if (entrepot == NULL) {
        fprintf(stderr, "ERREUR CRITIQUE : Echec d'allocation memoire.\n");
        fprintf(stderr, "Le systeme de securite ne peut pas initialiser.\n");
        return EXIT_FAILURE;
    }
    printf("  -> Entrepot alloue a l'adresse : %p\n", (void *)entrepot);
    printf("  -> Taille totale : %zu octets\n",
           (size_t)(NB_DRONES * sizeof(struct Drone)));

    /* PHASE 2 : Initialisation */
    printf("\n[PHASE 2] Initialisation des positions radar...\n");
    initialiserEssaim(entrepot, NB_DRONES);
    printf("  -> %d drones initialises avec coordonnees 3D aleatoires.\n", NB_DRONES);

    printf("  -> Exemple des 5 premieres positions (verification) :\n");
    {
        int k;
        for (k = 0; k < 5; k++) {
            struct Drone *dronePtr = entrepot + k;
            printf("     Drone #%d : (%.2f, %.2f, %.2f)\n",
                   dronePtr->id, dronePtr->x, dronePtr->y, dronePtr->z);
        }
    }

    /* PHASE 3 : Execution */
    printf("\n[PHASE 3] Recherche de la paire la plus proche (Divide & Conquer)...\n");
    {
        clock_t tDebut = clock();
        resultat = chercherPlusProche(entrepot, NB_DRONES);
        clock_t tFin   = clock();
        double  tempsMs = ((double)(tFin - tDebut) / CLOCKS_PER_SEC) * 1000.0;
        printf("  -> Temps d'execution : %.3f ms\n", tempsMs);
    }

    /* PHASE 4 : Resultat et alerte */
    printf("\n[PHASE 4] Resultat de l'analyse de collision :\n");
    afficherResultat(resultat);

    if (resultat.dist < ESPACE_MIN_METRES) {
        printf("\n  *** ALERTE CRITIQUE : RISQUE DE COLLISION DETECTE ! ***\n");
        printf("  *** Distance : %.4f m < Seuil : %.4f m ***\n",
               resultat.dist, ESPACE_MIN_METRES);
        printf("  *** MANOEUVRE D'EVITEMENT A DECLENCER IMMEDIATEMENT ! ***\n");
    } else {
        printf("\n  [OK] Aucune collision imminente detectee.\n");
    }

    /* PHASE 5 : Liberation memoire */
    printf("\n[PHASE 5] Liberation de l'entrepot memoire...\n");
    libererEntrepot(entrepot);
    printf("  -> Memoire liberee. Systeme en securite.\n");

    printf("\n=============================================================\n");
    printf(" FIN DU CYCLE DE DETECTION — SYSTEME OPERATIONNEL\n");
    printf("=============================================================\n");

    return EXIT_SUCCESS;
}

/* --- allouerEntrepot --- */
struct Drone *allouerEntrepot(int n) {
    struct Drone *ptr = (struct Drone *)calloc((size_t)n, sizeof(struct Drone));
    if (ptr == NULL) {
        return NULL;
    }
    return ptr;
}

/* --- initialiserEssaim --- */
void initialiserEssaim(struct Drone *entrepot, int n) {
    int i;
    srand((unsigned int)time(NULL));

    for (i = 0; i < n; i++) {
        struct Drone *courant = entrepot + i;

        courant->id = i + 1;
        courant->x = BORDURE_X_MIN + (float)rand() / (float)RAND_MAX
                     * (BORDURE_X_MAX - BORDURE_X_MIN);
        courant->y = BORDURE_Y_MIN + (float)rand() / (float)RAND_MAX
                     * (BORDURE_Y_MAX - BORDURE_Y_MIN);
        courant->z = BORDURE_Z_MIN + (float)rand() / (float)RAND_MAX
                     * (BORDURE_Z_MAX - BORDURE_Z_MIN);
    }
}

/* --- distanceEuclidienne3D : sqrt((x2-x1)^2 + (y2-y1)^2 + (z2-z1)^2) --- */
float distanceEuclidienne3D(const struct Drone *a, const struct Drone *b) {
    float dx = b->x - a->x;
    float dy = b->y - a->y;
    float dz = b->z - a->z;
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

/* --- minResultat --- */
struct ResultatCollision minResultat(struct ResultatCollision a, struct ResultatCollision b) {
    if (a.dist <= b.dist) {
        return a;
    }
    return b;
}

/* --- Comparateurs qsort --- */
static int comparerX(const void *a, const void *b) {
    const struct Drone *da = *(const struct Drone **)a;
    const struct Drone *db = *(const struct Drone **)b;
    float diff = da->x - db->x;
    if (diff < 0.0f) return -1;
    if (diff > 0.0f) return  1;
    return 0;
}

static int comparerY(const void *a, const void *b) {
    const struct Drone *da = *(const struct Drone **)a;
    const struct Drone *db = *(const struct Drone **)b;
    float diff = da->y - db->y;
    if (diff < 0.0f) return -1;
    if (diff > 0.0f) return  1;
    return 0;
}

/* --- construireTableauPointeursX --- */
static struct Drone **construireTableauPointeursX(struct Drone *debut, int n) {
    int i;
    struct Drone **tableau = (struct Drone **)malloc((size_t)n * sizeof(struct Drone *));
    if (tableau == NULL) {
        return NULL;
    }
    for (i = 0; i < n; i++) {
        *(tableau + i) = debut + i;
    }
    qsort(tableau, (size_t)n, sizeof(struct Drone *), comparerX);
    return tableau;
}

/* --- construireTableauPointeursY --- */
static struct Drone **construireTableauPointeursY(struct Drone *debut, int n) {
    int i;
    struct Drone **tableau = (struct Drone **)malloc((size_t)n * sizeof(struct Drone *));
    if (tableau == NULL) {
        return NULL;
    }
    for (i = 0; i < n; i++) {
        *(tableau + i) = debut + i;
    }
    qsort(tableau, (size_t)n, sizeof(struct Drone *), comparerY);
    return tableau;
}

/* --- filtrerStrip : drones dont |x - midX| < delta --- */
void filtrerStrip(struct Drone **Py, int n, float midX, float delta,
                  struct Drone **strip, int *outTaille) {
    int i;
    int count = 0;
    for (i = 0; i < n; i++) {
        struct Drone *p = *(Py + i);
        float diffX = p->x - midX;
        if (diffX < 0.0f) diffX = -diffX;
        if (diffX < delta) {
            *(strip + count) = p;
            count++;
        }
    }
    *outTaille = count;
}

/* --- distanceStrip : paire la plus proche dans la bande — O(n) --- */
float distanceStrip(struct Drone **strip, int tailleStrip, float delta,
                    struct Drone **outA, struct Drone **outB) {
    int i, j;
    float minDist = delta;
    *outA = NULL;
    *outB = NULL;

    for (i = 0; i < tailleStrip; i++) {
        struct Drone *pi = *(strip + i);
        for (j = i + 1; j < tailleStrip; j++) {
            struct Drone *pj = *(strip + j);

            float dy = pj->y - pi->y;
            if (dy < 0.0f) dy = -dy;
            /* Rupture valide uniquement si strip est trie par Y.
               Sans ce tri, la condition d'arret est incorrecte. */
            if (dy >= minDist) {
                break;
            }

            float dz = pj->z - pi->z;
            if (dz < 0.0f) dz = -dz;
            /* On saute sur dz >= delta mais on ne sort pas de la boucle :
               un drone plus loin en Z peut avoir un voisin Y proche. */
            if (dz >= minDist) {
                continue;
            }

            float d = distanceEuclidienne3D(pi, pj);
            if (d < minDist) {
                minDist = d;
                *outA = pi;
                *outB = pj;
            }
        }
    }
    return minDist;
}

/* --- recursifPlusProche : T(n) = 2*T(n/2) + O(n) => O(n log n) --- */
struct ResultatCollision recursifPlusProche(struct Drone **Px, struct Drone **Py, int n) {
    struct ResultatCollision resultat;
    resultat.d1 = NULL;
    resultat.d2 = NULL;
    resultat.dist = FLT_MAX;

    if (n <= 3) {
        int i, j;
        for (i = 0; i < n; i++) {
            for (j = i + 1; j < n; j++) {
                struct Drone *a = *(Px + i);
                struct Drone *b = *(Px + j);
                float d = distanceEuclidienne3D(a, b);
                if (d < resultat.dist) {
                    resultat.dist = d;
                    resultat.d1 = a;
                    resultat.d2 = b;
                }
            }
        }
        return resultat;
    }

    int mid = n / 2;
    struct Drone *midPoint = *(Px + mid);
    float midX = midPoint->x;

    struct Drone **PxGauche = (struct Drone **)malloc((size_t)mid * sizeof(struct Drone *));
    struct Drone **PxDroit  = (struct Drone **)malloc((size_t)(n - mid) * sizeof(struct Drone *));

    if (PxGauche == NULL || PxDroit == NULL) {
        free(PxGauche);
        free(PxDroit);
        return resultat;
    }

    {
        int i;
        for (i = 0; i < mid; i++) {
            *(PxGauche + i) = *(Px + i);
        }
        for (i = mid; i < n; i++) {
            *(PxDroit + (i - mid)) = *(Px + i);
        }
    }

    struct Drone **PyGauche = (struct Drone **)malloc((size_t)mid * sizeof(struct Drone *));
    struct Drone **PyDroit  = (struct Drone **)malloc((size_t)(n - mid) * sizeof(struct Drone *));

    if (PyGauche == NULL || PyDroit == NULL) {
        free(PxGauche);
        free(PxDroit);
        free(PyGauche);
        free(PyDroit);
        return resultat;
    }

    {
        int i;
        int gIdx = 0, dIdx = 0;
        for (i = 0; i < n; i++) {
            struct Drone *p = *(Py + i);
            if (p->x <= midX && gIdx < mid) {
                *(PyGauche + gIdx) = p;
                gIdx++;
            } else if (dIdx < (n - mid)) {
                *(PyDroit + dIdx) = p;
                dIdx++;
            } else {
                /* ATTENTION : si gIdx et dIdx sont tous deux pleins, le drone est ignore.
                   Cas theoriquement impossible si Px et Py contiennent exactement les memes elements. */
                if (gIdx < mid) {
                    *(PyGauche + gIdx) = p;
                    gIdx++;
                }
            }
        }
    }

    struct ResultatCollision resGauche = recursifPlusProche(PxGauche, PyGauche, mid);
    struct ResultatCollision resDroit  = recursifPlusProche(PxDroit, PyDroit, n - mid);

    resultat = minResultat(resGauche, resDroit);
    float delta = resultat.dist;

    struct Drone **strip = (struct Drone **)malloc((size_t)n * sizeof(struct Drone *));
    int tailleStrip = 0;

    if (strip != NULL) {
        struct Drone *stripA = NULL;
        struct Drone *stripB = NULL;
        float distStrip;

        filtrerStrip(Py, n, midX, delta, strip, &tailleStrip);

        distStrip = distanceStrip(strip, tailleStrip, delta, &stripA, &stripB);

        if (distStrip < delta) {
            resultat.dist = distStrip;
            resultat.d1 = stripA;
            resultat.d2 = stripB;
        }

        free(strip);
    }

    free(PxGauche);
    free(PxDroit);
    free(PyGauche);
    free(PyDroit);

    return resultat;
}

/* --- chercherPlusProche : point d'entree public --- */
struct ResultatCollision chercherPlusProche(struct Drone *debut, int n) {
    struct ResultatCollision resultat;
    struct Drone **Px = NULL;
    struct Drone **Py = NULL;

    Px = construireTableauPointeursX(debut, n);
    Py = construireTableauPointeursY(debut, n);

    /* Si Px est NULL apres malloc mais Py non (ou inverse),
       free(NULL) est no-op, donc pas de double-free. */
    if (Px == NULL || Py == NULL) {
        resultat.d1 = NULL;
        resultat.d2 = NULL;
        resultat.dist = FLT_MAX;
        free(Px);
        free(Py);
        return resultat;
    }

    resultat = recursifPlusProche(Px, Py, n);

    free(Px);
    free(Py);

    return resultat;
}

/* --- afficherResultat --- */
void afficherResultat(struct ResultatCollision res) {
    if (res.d1 == NULL || res.d2 == NULL) {
        printf("  [ERREUR] Aucun resultat disponible.\n");
        return;
    }
    printf("  Drone A : ID=%d, Position=(%.4f, %.4f, %.4f)\n",
           res.d1->id, res.d1->x, res.d1->y, res.d1->z);
    printf("  Drone B : ID=%d, Position=(%.4f, %.4f, %.4f)\n",
           res.d2->id, res.d2->x, res.d2->y, res.d2->z);
    printf("  Distance euclidienne 3D : %.6f metres\n", res.dist);
}

/* --- libererEntrepot --- */
void libererEntrepot(struct Drone *entrepot) {
    if (entrepot != NULL) {
        free(entrepot);
    }
}

