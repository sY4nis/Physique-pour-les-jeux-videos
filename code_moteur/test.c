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
} particle_t;

// structure correspondant au système que nous simulons
typedef struct world_t { 
    int num_parts;
    int num_res;
    particle_t* particles;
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

particle_t init_part( float x , float y){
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
void reset(int num_p, particle_t * parts){
    for (int i = 0 ; i< num_p;i++){
        parts[i].forces = (vec2_t) {0.0f,0.0f}; 
        vec2_t b =(vec2_t) {0.0f,-1.0f}; 
        vec2_t g = scale_vec(b,parts[i].mass*9.81); // calcul de la gravité
        parts[1].forces = add_vec(parts[i].forces,g);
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

    //Cree les particules particule
    particle_t p_spring = init_part(0.0f,0.0f);
    num_p += 1;
    particle_t p1 = init_part(5.0f,1.0f);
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

    //Ajoute au tableau
    parts[0] = p_spring; 
    parts[1] = p1;
    res[0] = ressort;
  
    //Mets à jour le monde
    world.particles = parts;
    world.num_parts = num_p;
    world.res = res;
    world.num_res = num_r;
}

//used to decouple the physics' dt from the get_dt/gl4d framerate
double accumulator = 0.0;

//Main loop
void sim_step(void) {
    const double fixed_dt = 1.0 / 60.0;
    double dt = get_dt();

    particle_t *parts = world.particles;
    res_t *res = world.res;
    vec2_t dx;
    accumulator += dt;
    vec2_t acceleration;



    while(accumulator >= fixed_dt){

        //RESET 
        reset(world.num_parts,parts);

        //appliquer les forces ici 
        dx= sub_vec(parts[0].pos,parts[1].pos);
        float distance = norm_vec(dx);
        printf("%f\n",distance);
        float extension = distance - res[0].l0;
        vec2_t n = scale_vec(dx,1.0f/distance);
        vec2_t f = scale_vec(n,extension*res[0].k);
        //ressort 
        parts[res[0].a].forces = add_vec(parts[res[0].a].forces,scale_vec(f,-1.0f));
        parts[res[0].b].forces = add_vec(parts[res[0].b].forces,f);



        

        //update positions
        parts[0].forces = (vec2_t) {0.0f,0.0f};
        parts[0].velocity = (vec2_t) {0.0f,0.0f};
        for(int i = 0; i < world.num_parts; i++){
            if(distance == 0 ){
                break;
            }
           // parts[i].forces = k;
            acceleration = scale_vec(parts[i].forces, 1.0/ parts[i].mass);
            parts[i].velocity= add_vec(parts[i].velocity,scale_vec(acceleration,dt));
            parts[i].pos.x+= parts[i].velocity.x*dt;
            parts[i].pos.y+= parts[i].velocity.y*dt;
            
        }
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
        //printf("%f %f",parts[i].pos.x,parts[i].pos.y);
    }
}  

void world_free(void) {
    //EXO
}


    //dx = sub_vec(parts[springs[0].a].pos, clou);
            // float dist = norm_vec(dx);
            // float extension = dist - springs[0].l0;
            // vec2_t n =scale_vec(dx, springs[0].l0/dist);
            // vec2_t f = scale_vec(n,extension*springs[0].k);
            // parts[springs[0].a].forces= add_vec(parts[springs[0].a].forces,f);
            // parts[springs[0].b].forces= add_vec(parts[springs[0].b].forces,scale_vec(f,-1));
            // parts[i].forces+= scale_vec(k,sub_vec(parts[res.a].pos, ));