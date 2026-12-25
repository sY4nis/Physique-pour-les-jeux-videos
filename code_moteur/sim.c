#include <GL4D/gl4dummies.h>
#include <GL4D/gl4dm.h>
#include <GL4D/gl4dg.h>
#include <GL4D/gl4du.h>
#include <assert.h>
#include <math.h>
//Rand
#include <stdlib.h>
#include <time.h>

//structure correspondant à la position d'une particule dans un espace en 2 dimensions
typedef struct vec2_t {
  float x;
  float y;
} vec2_t;

typedef struct res_t{
    int a ; // lien par l'indice des deux parts 
    int b; // lien par l'indice des deux parts 
    float l0;
    float k; 
}res_t;

//structure correspondant à une seule particule
typedef struct particle_t {
  float mass; //masse de la particule 
  vec2_t pos; //position sur la ligne
  vec2_t velocity; //vitesse 
  vec2_t forces; //force
  float radius; //rayon (pour le rendu et les collisions)
  float color[4]; //couleur de la particule (pour le rendu)
  int fix;
} particle_t;

// structure correspondant au système que nous simulons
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

//
float dot_vec(vec2_t u, vec2_t v){
    return u.x*v.x + u.y*v.y;
                                 
}

//disrance d'un vecteur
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
    new_res.l0 = 0.2f;
    new_res.k = 10.5;
    return new_res;
}
void apply_forces(int num_r, res_t *res, particle_t *parts){
    for(int i = 0; i < num_r; i++){
        vec2_t dx = sub_vec(parts[res[i].a].pos, parts[res[i].b].pos);
        float distance = norm_vec(dx);
        if(distance == 0.0f){
            continue;
        }
        float extension = distance - res[i].l0;
        vec2_t n = scale_vec(dx, 1.0f/distance);
        vec2_t f = scale_vec(n, extension*res[i].k);
        // ressort
        parts[res[i].a].forces = add_vec(parts[res[i].a].forces, scale_vec(f, -1.0f));
        parts[res[i].b].forces = add_vec(parts[res[i].b].forces, f);

        vec2_t b =(vec2_t) {0.0f,-1.0f}; 
        vec2_t g = scale_vec(b,parts[i].mass*9.81); // calcul de la gravité
        parts[i].forces = add_vec(parts[i].forces,g);
    }
}

void contraintes(int num_p, particle_t * fix_p){
    for(int i = 0; i < num_p; i++){
        fix_p[i].forces = (vec2_t) {0.0f,0.0f}; 
        fix_p[i].velocity = (vec2_t) {0.0f,0.0f}; 
    }
}

void update_position(int num_p, particle_t * parts,double dt,vec2_t acceleration){
    for(int i = 0; i < num_p; i++){
        if(parts[i].fix == 1){
            //APPLY IMPULSE PEUT ETRE ? (_FAIRE EN SORTE QUE LA PART REVIENNENT À SA PLACE )
        }else{
            acceleration = scale_vec(parts[i].forces, 1.0/ parts[i].mass);
            parts[i].velocity= add_vec(parts[i].velocity,scale_vec(acceleration,dt));
            parts[i].pos.x+= parts[i].velocity.x*dt;
            parts[i].pos.y+= parts[i].velocity.y*dt;
        }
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

//initialises the world
void sim_init(void) {
    //couleur des particles
    srand(time(NULL));
    int num_p = 0;
    int num_r= 0;
    int num_fix =0;

    //Cree les particules particule
    particle_t p_spring = init_part(0.0f,0.0f,0);
    num_p += 1;
    num_fix += 1;
    particle_t p1 = init_part(0.0f, -0.5f,1);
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
    world.num_res = num_r;
    world.num_fix = num_fix;
}

//used to decouple the physics' dt from the get_dt/gl4d framerate
double accumulator = 0.0;

//Main loop
void sim_step(void) {
    const double fixed_dt = 1.0 / 60.0;
    double dt = get_dt();
    particle_t *parts = world.particles;
    particle_t *fix_p = world.fix_p;
    accumulator += dt;
    vec2_t acceleration;

    while(accumulator >= fixed_dt){
        apply_forces(world.num_res,world.res,parts);
        contraintes(world.num_parts,fix_p);
        update_position(world.num_parts,parts,dt,acceleration);

        accumulator -= dt;
        dt = get_dt();
    }

}  

void spring_draw(GLuint pId, GLuint objId){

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
//RESTER SUR UNE COURBE*
