#include <GL4D/gl4dummies.h>
#include <GL4D/gl4dm.h>
#include <GL4D/gl4dg.h>
#include <GL4D/gl4du.h>
#include <assert.h>
#include <math.h>
//Rand
#include <stdlib.h>
#include <time.h>

typedef struct vec2_t {
  float x;
  float y;
} vec2_t;

//spring
typedef struct res_t{
    int a ; // lien par l'indice des deux particuless 
    int b; // lien par l'indice des deux particules 
    float l0;
    float k; 
}res_t;

typedef struct particle_t {
  float mass; //masse de la particule 
  vec2_t pos; //position sur la ligne
  vec2_t velocity; //vitesse 
  vec2_t forces; //force
  float radius; //rayon (pour le rendu et les collisions)
  float color[4]; //couleur de la particule (pour le rendu)
  int fix;
} particle_t;

typedef struct world_t { 
    int num_parts;
    int num_res;
    int num_fix;
    particle_t* particles;
    particle_t* fix_p;
    res_t* res;
} world_t;

static world_t world;

vec2_t add_vec(vec2_t u, vec2_t v){
    vec2_t new_vec;
    new_vec.x= u.x + v.x;
    new_vec.y= u.y + v.y;
    return new_vec; 
}
vec2_t sub_vec(vec2_t u, vec2_t v){
    vec2_t new_vec;
    new_vec.x= u.x - v.x;
    new_vec.y= u.y - v.y;
    return new_vec;
}
vec2_t scale_vec(vec2_t u, float c){
    vec2_t new_vect2;
    new_vect2.x = c*u.x;
    new_vect2.y = c*u.y;
    return new_vect2;
}

float dot_vec(vec2_t u, vec2_t v){
    return u.x*v.x + u.y*v.y;                         
}

//longueur d'un vecteur c'est aussi sa norm apparemment 
float norm_vec(vec2_t u){
    return sqrtf(dot_vec(u,u));
}

float rand_f(void) {
    return (rand() % 100) / 100.0f;
}

particle_t init_part( float x , float y,int fix){
    particle_t new_p; 
    //Init la part
    new_p.mass = 1.0f;
    new_p.velocity = (vec2_t) {0.0f,0.0f};
    new_p.pos = (vec2_t) {x,y};
    new_p.radius = 0.1;
    new_p.color[0] = rand_f();
    new_p.color[1] = rand_f();
    new_p.color[2] = rand_f();
    new_p.color[3] = 1.0f;
    new_p.forces = (vec2_t) {0.0f,0.0f};
    if(fix){
        new_p.fix = 0;
    }else{
        new_p.fix = 1;
    }
    return new_p;
}

res_t init_res(int a, int b){
    res_t new_res;
    new_res.a = a;
    new_res.b = b;
    //longueur res
    new_res.l0 = 0.5f;
    new_res.k = 50.0;
    return new_res;
}

void apply_forces(int num_r, res_t *res, int num_p, particle_t *parts){
    // Pour evier que les forces s'accumulent n'importe comment 
    for(int i = 0; i< num_p; i++){
        parts[i].forces = (vec2_t) {0.0f,0.0f}; 
    }
    for(int i = 0; i < num_r; i++){
        //dx c'est l'ecart entre deux parts du ressort
        vec2_t dx = sub_vec(parts[res[i].a].pos, parts[res[i].b].pos);
        //longueur de l'ecart de deux parts
        float distance = norm_vec(dx);
        if(distance == 0.0f){
            continue;
        }
        float extension = distance - res[i].l0;
        //direction
        vec2_t n = scale_vec(dx, 1.0f/distance);
        // dans quel direction s'applique la force
        vec2_t f = scale_vec(n, extension*res[i].k);
        // ressort
        parts[res[i].a].forces = add_vec(parts[res[i].a].forces, scale_vec(f, -1.0f));
        parts[res[i].b].forces = add_vec(parts[res[i].b].forces, f);

    }
    for(int i = 0; i < num_p; i++){
           //bas
           vec2_t b =(vec2_t) {0.0f,-1.0f}; 
           vec2_t g = scale_vec(b,parts[i].mass*9.81);
           parts[i].forces = add_vec(parts[i].forces,g);
    }
}
void update_vitesse(int num_p, particle_t * parts, double dt){
    for(int i = 0; i < num_p; i++){
        vec2_t acceleration = scale_vec(parts[i].forces, 1.0/ parts[i].mass);
        parts[i].velocity= add_vec(parts[i].velocity,scale_vec(acceleration,dt));
    }
}

void apply_contraintes(int num_p, particle_t* parts, int num_r, res_t *res){
    for(int i = 0; i < num_p; i++){
        //fix
        if(parts[i].fix){
            parts[i].forces = (vec2_t) {0.0f,0.0f}; 
            parts[i].velocity = (vec2_t) {0.0f,0.0f}; 
        }
    }
    //part doit tjrs rester à la meme distance du clou 
    vec2_t dx;
    for(int i = 0; i< num_r; i++){
        res_t current_r = res[i];
        dx = sub_vec(parts[current_r.b].pos, parts[current_r.a].pos); 
        float distance = norm_vec(dx);
        if(distance == 0.0f){
            continue;
        }
        vec2_t n = scale_vec(dx, 1.0f/distance);
        //à quel point
        float vel_rope = dot_vec(parts[current_r.b].velocity,n);
        //trop loin
        float loin = distance - current_r.l0;
        vec2_t dist_fix = scale_vec(n, vel_rope + 10.0f*loin);
        //hmmm non tu ne vas pas là bas !
        parts[current_r.b].velocity = sub_vec(parts[current_r.b].velocity, dist_fix);
    }
}


void update_position(int num_p, particle_t * parts,double dt){
    for(int i = 0; i < num_p; i++){
        parts[i].pos.x+= parts[i].velocity.x*dt;
        parts[i].pos.y+= parts[i].velocity.y*dt;
    }
}

//récupère dt
double get_dt() {
  static double pt = -1.0;
  double t, dt;
  if (pt < 0.0) {
    pt = gl4dGetElapsedTime();
  }
  dt = ((t = gl4dGetElapsedTime()) - pt) / 1000.0;
  pt = t;
  return dt;
}

//initialises THE WORLD...
void sim_init(void) {
    srand(time(NULL));
    int num_p = 0;
    int num_r= 0;
    int num_fix =0;

    //Cree les particules particule
    particle_t p_spring = init_part(0.0f,0.0f,0);
    num_p += 1;
    num_fix += 1;
    particle_t p1 = init_part(0.5f, 0.0f,1);
    num_p += 1;
    //ressort
    res_t ressort = init_res(0,1);
    num_r += 1;
    
    //Creer les tableaux
    particle_t * parts = malloc(num_p * sizeof(particle_t));
    if(parts == NULL){
        return;
    }
    res_t * res = malloc(num_r * sizeof(res_t));
    if(res == NULL){
        return;
    }
    particle_t * fix_p = malloc(num_p * sizeof(particle_t));
    if(fix_p == NULL){
        return;
    }
    
    //Ajoute au tableau
    parts[0] = p_spring; 
    parts[1] = p1;
    res[0] = ressort;
    fix_p[0] = p_spring;
  
    //Mets à jour le monde
    world.particles = parts;
    world.fix_p = fix_p;
    world.num_parts = num_p;
    world.res = res;
    world.num_fix = num_fix;
    // mettre à 0 à la fin
    world.num_res = num_r;
}

double accumulator = 0.0;

//Main loop
void sim_step(void) {
    const double fixed_dt = 1.0 / 60.0;
    double dt = get_dt();
    accumulator += dt;

    while(accumulator >= fixed_dt){
        apply_forces(world.num_res,world.res,world.num_parts,world.particles);
        update_vitesse(world.num_parts,world.particles,fixed_dt);
        apply_contraintes(world.num_parts,world.particles,world.num_res,world.res);
        update_position(world.num_parts,world.particles,fixed_dt);
        accumulator -= fixed_dt;
    }
}

//s01
void spring_draw(GLuint pId, GLuint objId) {
    for(int i = 0; i < world.num_res; i++){
        int a = world.res[i].a;
        int b = world.res[i].b;

        vec2_t posA = world.particles[a].pos;
        vec2_t posB = world.particles[b].pos;

        vec2_t d = sub_vec(posB, posA);
        float length = norm_vec(d);
        float angle = atan2f(d.y, d.x);

        vec2_t midpoint = scale_vec(add_vec(posA, posB), 0.5f);

        gl4duBindMatrix("model");
        gl4duLoadIdentityf();
        gl4duTranslatef(midpoint.x, midpoint.y, 0.0f);
        gl4duRotatef(angle * 180.0f / M_PI - 90.0f, 0.0f, 0.0f, 1.0f);
        gl4duScalef(0.01f, (length)/2.0f, 0.0f); //should show when it stretches/compresses i.e. when length is not just spring.l0
        gl4duSendMatrices();
        glUniform4fv(glGetUniformLocation(pId, "couleur"), 1, world.particles[0].color);
        gl4dgDraw(objId);
    }
} 

void particle_draw(GLuint pId, GLuint objId) {
    for(int i = 0; i < world.num_parts; i++){
        particle_t* parts = world.particles;
        gl4duBindMatrix("model");
        gl4duLoadIdentityf();
        gl4duTranslatef(parts[i].pos.x, parts[i].pos.y, 0.0f);
        gl4duScalef(parts[i].radius, parts[i].radius, parts[i].radius);
        gl4duSendMatrices();
        glUniform4fv(glGetUniformLocation(pId, "couleur"), 1, parts[i].color);
        gl4dgDraw(objId);
    }
}  

void world_free(void) {
    //EXO
}
//TODO LIST 
//Contraintes
//RESTER SUR PLACE
//DISTANCE FIXE

