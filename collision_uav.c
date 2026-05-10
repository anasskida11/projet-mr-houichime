/**
 * ============================================================
 *  SYSTEME DE DETECTION DE COLLISION POUR ESSAIM UAV
 *  Ecole des Sciences de l'Information
 *  Programmation Avancee en C
 *  Pr. Tarik HOUICHIME
 *  Projet Industriel
 * ============================================================
 *
 *  OBJECTIF :
 *  Detecter la paire de drones la plus proche dans un essaim UAV.
 *
 *  ARCHITECTURE :
 *  Algorithme Divide-and-Conquer inspire du probleme
 *  Closest Pair of Points en 3D.
 *
 *  COMPLEXITE :
 *  O(n log^2 n)
 *
 *  CONTRAINTES RESPECTEES :
 *  - Implementation complete en langage C.
 *  - Allocation dynamique avec malloc et liberation avec free.
 *  - Verification systematique des allocations memoire.
 *  - Code rigoureusement commente.
 *  - Interdiction stricte de l'indexation par crochets.
 *  - Acces aux elements uniquement par arithmetique de pointeurs.
 *
 *  COMPILATION :
 *  gcc -O2 -Wall -Wextra -o collision_uav main.c -lm
 *
 * ============================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <time.h>
#include <locale.h>

#ifdef _WIN32
#include <windows.h>
#endif

/* ============================================================
 *  SECTION 1 : CONFIGURATION DE LA CONSOLE
 * ============================================================
 *
 * Sous Windows, certains caracteres speciaux peuvent mal s'afficher
 * dans la console Code::Blocks. Cette fonction force l'utilisation
 * de l'encodage UTF-8 lorsque le programme est execute sous Windows.
 *
 * Pour eviter tout probleme d'affichage, les messages de sortie
 * utilisent principalement des caracteres ASCII simples.
 */
static void configurer_console(void) {
#ifdef _WIN32
    system("chcp 65001 > nul");
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);
#endif

    setlocale(LC_ALL, "");
}

/* ============================================================
 *  SECTION 2 : STRUCTURE DE DONNEE PRINCIPALE
 * ============================================================
 *
 * La structure Drone represente un micro-drone autonome.
 *
 * Champs :
 * - id : identifiant unique du drone
 * - x  : coordonnee Est-Ouest
 * - y  : coordonnee Nord-Sud
 * - z  : altitude
 */
struct Drone {
    int   id;
    float x;
    float y;
    float z;
};

/* ============================================================
 *  SECTION 3 : STRUCTURE DU RESULTAT
 * ============================================================
 *
 * La structure PaireProche encapsule le resultat de l'algorithme.
 *
 * Elle contient :
 * - un pointeur vers le premier drone
 * - un pointeur vers le second drone
 * - la distance minimale entre les deux drones
 */
typedef struct {
    struct Drone *drone_a;
    struct Drone *drone_b;
    float distance;
} PaireProche;

/* ============================================================
 *  SECTION 4 : ACCES SECURISE PAR ARITHMETIQUE DE POINTEURS
 * ============================================================
 *
 * Cette fonction remplace volontairement toute indexation directe.
 * Au lieu d'utiliser une notation interdite de type tableau indice,
 * on accede a l'element souhaite avec base plus decalage.
 */
static inline struct Drone *drone_at(struct Drone *base, int decalage) {
    return base + decalage;
}

/* ============================================================
 *  SECTION 5 : CALCUL DE DISTANCE EUCLIDIENNE EN 3D
 * ============================================================
 *
 * Cette fonction calcule la distance entre deux drones dans un
 * espace tridimensionnel.
 *
 * Formule :
 * distance = sqrt((x2 - x1)^2 + (y2 - y1)^2 + (z2 - z1)^2)
 */
static float distance_euclidienne_3d(const struct Drone *a,
                                     const struct Drone *b) {
    float dx;
    float dy;
    float dz;

    dx = a->x - b->x;
    dy = a->y - b->y;
    dz = a->z - b->z;

    return sqrtf(dx * dx + dy * dy + dz * dz);
}

/* ============================================================
 *  SECTION 6 : COMPARATEURS POUR LE TRI QSORT
 * ============================================================
 *
 * Les tris sont effectues sur des pointeurs vers drones.
 * Les structures Drone ne sont donc jamais deplacees en memoire.
 * Cela permet de reduire le cout des copies et de conserver
 * le tableau principal intact.
 */

/* Comparateur selon l'axe X */
static int cmp_x(const void *pa, const void *pb) {
    const struct Drone *a;
    const struct Drone *b;

    a = *(const struct Drone **)pa;
    b = *(const struct Drone **)pb;

    if (a->x < b->x) {
        return -1;
    }

    if (a->x > b->x) {
        return 1;
    }

    return 0;
}

/* Comparateur selon l'axe Y */
static int cmp_y(const void *pa, const void *pb) {
    const struct Drone *a;
    const struct Drone *b;

    a = *(const struct Drone **)pa;
    b = *(const struct Drone **)pb;

    if (a->y < b->y) {
        return -1;
    }

    if (a->y > b->y) {
        return 1;
    }

    return 0;
}

/* ============================================================
 *  SECTION 7 : FORCE BRUTE POUR LES PETITS SOUS-ENSEMBLES
 * ============================================================
 *
 * Lorsque le nombre de drones devient faible, il est plus efficace
 * d'utiliser une comparaison directe de toutes les paires possibles.
 *
 * Cette fonction est utilisee comme cas de base de la recursion.
 */
static PaireProche paire_brute(struct Drone **ptrs, int n) {
    PaireProche resultat;
    int i;
    int j;

    resultat.drone_a = NULL;
    resultat.drone_b = NULL;
    resultat.distance = FLT_MAX;

    for (i = 0; i < n - 1; i++) {
        for (j = i + 1; j < n; j++) {
            struct Drone *da;
            struct Drone *db;
            float distance;

            da = *(ptrs + i);
            db = *(ptrs + j);

            distance = distance_euclidienne_3d(da, db);

            if (distance < resultat.distance) {
                resultat.distance = distance;
                resultat.drone_a = da;
                resultat.drone_b = db;
            }
        }
    }

    return resultat;
}

/* ============================================================
 *  SECTION 8 : ANALYSE DE LA BANDE CENTRALE
 * ============================================================
 *
 * Apres la division gauche droite, une paire plus proche peut se
 * situer de part et d'autre de la frontiere.
 *
 * On construit donc une bande autour de l'axe median et on compare
 * uniquement les drones suffisamment proches selon l'axe Y.
 */
static PaireProche paire_dans_bande(struct Drone **bande,
                                    int nombre,
                                    float delta) {
    PaireProche resultat;
    int i;
    int j;

    resultat.drone_a = NULL;
    resultat.drone_b = NULL;
    resultat.distance = delta;

    qsort(bande, (size_t)nombre, sizeof(struct Drone *), cmp_y);

    for (i = 0; i < nombre - 1; i++) {
        for (j = i + 1; j < nombre; j++) {
            struct Drone *da;
            struct Drone *db;
            float dy;
            float distance;

            da = *(bande + i);
            db = *(bande + j);

            dy = db->y - da->y;

            if (dy >= resultat.distance) {
                break;
            }

            distance = distance_euclidienne_3d(da, db);

            if (distance < resultat.distance) {
                resultat.distance = distance;
                resultat.drone_a = da;
                resultat.drone_b = db;
            }
        }
    }

    return resultat;
}

/* Taille maximale du cas de base traite par force brute */
#define SEUIL_BASE 8

/* ============================================================
 *  SECTION 9 : ALGORITHME RECURSIF DIVIDE-AND-CONQUER
 * ============================================================
 *
 * Principe :
 * 1. Les drones sont deja tries selon X.
 * 2. On divise le tableau en deux sous-ensembles.
 * 3. On cherche la meilleure paire a gauche.
 * 4. On cherche la meilleure paire a droite.
 * 5. On conserve la meilleure distance obtenue.
 * 6. On analyse la bande centrale pour detecter une paire croisee.
 * 7. On retourne la meilleure paire globale.
 */
static PaireProche closest_pair_rec(struct Drone **ptrs, int n) {
    int milieu;
    int i;
    int nombre_bande;
    float x_mediane;
    float delta;
    PaireProche gauche;
    PaireProche droite;
    PaireProche meilleur;
    struct Drone **bande;

    if (n <= SEUIL_BASE) {
        return paire_brute(ptrs, n);
    }

    milieu = n / 2;
    x_mediane = (*(ptrs + milieu))->x;

    gauche = closest_pair_rec(ptrs, milieu);
    droite = closest_pair_rec(ptrs + milieu, n - milieu);

    if (gauche.distance < droite.distance) {
        meilleur = gauche;
    } else {
        meilleur = droite;
    }

    delta = meilleur.distance;

    bande = (struct Drone **)malloc((size_t)n * sizeof(struct Drone *));

    if (bande == NULL) {
        fprintf(stderr, "ERREUR FATALE : allocation de la bande impossible.\n");
        exit(EXIT_FAILURE);
    }

    nombre_bande = 0;

    for (i = 0; i < n; i++) {
        struct Drone *drone_courant;
        float distance_x;

        drone_courant = *(ptrs + i);
        distance_x = drone_courant->x - x_mediane;

        if (distance_x < 0.0f) {
            distance_x = -distance_x;
        }

        if (distance_x < delta) {
            *(bande + nombre_bande) = drone_courant;
            nombre_bande++;
        }
    }

    if (nombre_bande >= 2) {
        PaireProche resultat_bande;

        resultat_bande = paire_dans_bande(bande, nombre_bande, delta);

        if (resultat_bande.drone_a != NULL &&
            resultat_bande.distance < meilleur.distance) {
            meilleur = resultat_bande;
        }
    }

    free(bande);

    return meilleur;
}

/* ============================================================
 *  SECTION 10 : INTERFACE PRINCIPALE DE DETECTION
 * ============================================================
 *
 * Cette fonction prepare les donnees avant l'appel recursif :
 * - verification du nombre de drones
 * - allocation d'un tableau de pointeurs
 * - initialisation par arithmetique de pointeurs
 * - tri initial selon X
 * - appel de l'algorithme recursif
 * - liberation de la memoire temporaire
 */
PaireProche detecter_collision(struct Drone *essaim, int n) {
    struct Drone **ptrs;
    PaireProche resultat;
    int i;

    if (n < 2) {
        PaireProche vide;

        vide.drone_a = NULL;
        vide.drone_b = NULL;
        vide.distance = FLT_MAX;

        return vide;
    }

    ptrs = (struct Drone **)malloc((size_t)n * sizeof(struct Drone *));

    if (ptrs == NULL) {
        fprintf(stderr, "ERREUR FATALE : allocation du tableau de pointeurs impossible.\n");
        exit(EXIT_FAILURE);
    }

    for (i = 0; i < n; i++) {
        *(ptrs + i) = drone_at(essaim, i);
    }

    qsort(ptrs, (size_t)n, sizeof(struct Drone *), cmp_x);

    resultat = closest_pair_rec(ptrs, n);

    free(ptrs);

    return resultat;
}

/* ============================================================
 *  SECTION 11 : GENERATION DYNAMIQUE DE L'ESSAIM
 * ============================================================
 *
 * Cette fonction cree un essaim de n drones avec des coordonnees
 * aleatoires dans un espace de simulation.
 *
 * Espace :
 * - X entre 0 et 1000 metres
 * - Y entre 0 et 1000 metres
 * - Z entre 0 et 500 metres
 */
static struct Drone *generer_essaim(int n) {
    struct Drone *essaim;
    int i;

    essaim = (struct Drone *)malloc((size_t)n * sizeof(struct Drone));

    if (essaim == NULL) {
        fprintf(stderr, "ERREUR FATALE : allocation de l'essaim impossible.\n");
        exit(EXIT_FAILURE);
    }

    srand((unsigned int)time(NULL));

    for (i = 0; i < n; i++) {
        struct Drone *drone_courant;

        drone_courant = drone_at(essaim, i);

        drone_courant->id = i + 1;
        drone_courant->x = (float)(rand() % 100000) / 100.0f;
        drone_courant->y = (float)(rand() % 100000) / 100.0f;
        drone_courant->z = (float)(rand() % 50000) / 100.0f;
    }

    return essaim;
}

/* ============================================================
 *  SECTION 12 : PROGRAMME PRINCIPAL
 * ============================================================
 *
 * Le programme principal realise les etapes suivantes :
 * 1. Configuration de la console.
 * 2. Generation dynamique de l'essaim.
 * 3. Detection de la paire critique.
 * 4. Affichage du rapport de risque.
 * 5. Verification de la contrainte temporelle.
 * 6. Liberation de la memoire principale.
 */
int main(void) {
    const int N = 10000;
    struct Drone *essaim;
    PaireProche alerte;
    clock_t debut;
    clock_t fin;
    double temps_ms;

    configurer_console();

    printf("============================================================\n");
    printf(" SYSTEME DE DETECTION DE COLLISION POUR ESSAIM UAV\n");
    printf(" Architecture : Divide-and-Conquer Closest Pair 3D\n");
    printf(" Complexite   : O(n log^2 n)\n");
    printf(" Nombre de drones : %d\n", N);
    printf("============================================================\n\n");

    printf("ETAPE 1 SUR 3 : generation de l'essaim en memoire dynamique.\n");

    essaim = generer_essaim(N);

    printf("Allocation reussie : %lu octets alloues sur le tas.\n\n",
           (unsigned long)N * sizeof(struct Drone));

    printf("ETAPE 2 SUR 3 : lancement de la detection de collision.\n");

    debut = clock();
    alerte = detecter_collision(essaim, N);
    fin = clock();

    temps_ms = (double)(fin - debut) / CLOCKS_PER_SEC * 1000.0;

    printf("\nETAPE 3 SUR 3 : resultat de l'analyse de risque.\n\n");

    if (alerte.drone_a == NULL || alerte.drone_b == NULL) {
        printf("Aucune paire critique detectee. Donnees insuffisantes.\n");
    } else {
        printf("+----------------------------------------------------------+\n");
        printf("|              ALERTE COLLISION IMMINENTE                 |\n");
        printf("+----------------------------------------------------------+\n");

        printf("Drone A : ID = %6d | Position = %.2f , %.2f , %.2f metres\n",
               alerte.drone_a->id,
               alerte.drone_a->x,
               alerte.drone_a->y,
               alerte.drone_a->z);

        printf("Drone B : ID = %6d | Position = %.2f , %.2f , %.2f metres\n",
               alerte.drone_b->id,
               alerte.drone_b->x,
               alerte.drone_b->y,
               alerte.drone_b->z);

        printf("Distance critique : %.6f metres\n", alerte.distance);
        printf("Temps execution   : %.3f ms\n", temps_ms);
        printf("Complexite        : O(n log^2 n)\n");

        printf("+----------------------------------------------------------+\n");
    }

    printf("\nVERIFICATION TEMPORELLE :\n");

    if (temps_ms < 1.0) {
        printf("RESULTAT : contrainte temps reel respectee, temps inferieur a 1 ms.\n");
    } else {
        printf("RESULTAT : avertissement, temps execution superieur a 1 ms.\n");
        printf("Temps mesure : %.3f ms.\n", temps_ms);
    }

    free(essaim);

    printf("\nMemoire liberee avec succes.\n");
    printf("Systeme pret pour le prochain cycle de detection.\n");

    return EXIT_SUCCESS;
}