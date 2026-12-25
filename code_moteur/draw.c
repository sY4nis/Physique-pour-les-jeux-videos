#include "GL4D/gl4du.h"
#include "sim.h"
#include <GL4D/gl4duw_SDL2.h>
#include <GL4D/gl4dm.h>
#include <GL4D/gl4dg.h>

static void init(void);
static void draw(void);
static void quit(void);

static GLuint _pId = 0;
static GLuint _bouleId = 0;
static GLuint _springId = 0;

/* largeur et hauteur de la fenêtre */
const int _ww = 600, _wh = 600;

/* créé la fenêtre, paramètre et lance le dessin */
int main(int argc, char ** argv) {
  if(!gl4duwCreateWindow(argc, argv, "Phys4Jeux", 0, 0, _ww, _wh, GL4DW_SHOWN))
    return 1;
  init();
  atexit(quit);
  gl4duwIdleFunc(sim_step);
  gl4duwDisplayFunc(draw);
  gl4duwMainLoop();
  return 0;
}

/* initialise des paramètres GL et GL4D */
void init(void) {
  SDL_GL_SetSwapInterval(1);
  sim_init();
  glEnable(GL_DEPTH_TEST);
  glClearColor(1.0f, 1.0f, 1.0f, 1.0f);
  _bouleId = gl4dgGenSpheref(20, 20);
  _springId = gl4dgGenQuadf();
  _pId = gl4duCreateProgram("<vs>shaders/basic.vs", "<fs>shaders/basic.fs", NULL);

  gl4duGenMatrix(GL_FLOAT, "model");
  gl4duGenMatrix(GL_FLOAT, "view");
  gl4duGenMatrix(GL_FLOAT, "proj");

  gl4duBindMatrix("proj");
  gl4duLoadIdentityf();
  gl4duOrthof(-1.0f, 1.0f, -_wh/(GLfloat)_ww, _wh/(GLfloat)_ww, 0.0f, 100.0f);
}

void draw(void) {

  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glUseProgram(_pId);

  gl4duBindMatrix("view");
  gl4duLoadIdentityf();
  gl4duLookAtf(0.0f, 0.0f, 12.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);

  particle_draw(_pId, _bouleId);
  spring_draw(_pId, _springId);
  
  glUseProgram(0);

}

void quit(void) {
  world_free();
  gl4duClean(GL4DU_ALL);
}
