#ifndef GAME_PAUSE_MENU_HPP
#define GAME_PAUSE_MENU_HPP

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>  // cv::EVENT_* (souris)

#include <string>
#include <vector>

/// Menu pause du jeu, au clavier ou à la souris. Ne connaît pas le jeu : il dit seulement
/// ce que le joueur a choisi.
class PauseMenu {
 public:
  enum class Action { None, Resume, Restart, Level1, Level2, Level3, Level4, Level5, Level6, Quit };
  /// Niveau demandé par une action Level1..Level6, 0 sinon.
  static int levelOf(Action a);

  PauseMenu();

  bool isOpen() const { return open_; }
  /// Ouvre le menu. `restartFirst` : "Recommencer le niveau" sélectionné (après une défaite),
  /// sinon "Reprendre".
  void open(bool restartFirst = false);
  void close() { open_ = false; }

  /// Touche (code de cv::waitKeyEx) : flèches ou z/s pour choisir, Entrée/Espace pour valider,
  /// Échap pour reprendre, r recommencer, 1 à 6 niveau, q quitter. Le menu se ferme sur toute action.
  Action onKey(int key);
  /// Souris (coordonnées de l'image) : survol = sélection, clic gauche = valider.
  Action onMouse(int event, cv::Point p);

  /// Dessine le menu par-dessus l'image (assombrie). `title` : ligne au-dessus des boutons.
  void draw(cv::Mat& img, const std::string& title);

  int selected() const { return selected_; }
  /// Rectangles des boutons pour une image de cette taille (utilisés par draw et les clics).
  std::vector<cv::Rect> layout(cv::Size img) const;
  /// Bouton sous ce point, ou -1.
  int itemAt(cv::Point p) const;

 private:
  struct Item {
    std::string label;
    Action action;
    int row;  ///< ligne du menu : les niveaux sont 3 par ligne
  };
  Action choose(int i);

  std::vector<Item> items_;
  int selected_ = 0;
  bool open_ = false;
  cv::Size lastSize_{640, 360};  ///< taille de la dernière image dessinée (pour les clics)
};

#endif
