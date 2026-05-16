import java.awt.*;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ForkJoinPool;
import java.util.concurrent.RecursiveAction;
import javax.swing.*;

// 1. MAIN DRIVER & GRAPHICS WINDOW
public class PhysicsSimulation extends JPanel {
    private final List<PhysicsObject> entities;
    private final Quadtree quadtree;
    private final ForkJoinPool threadPool;
    private final int width = 1200;
    private final int height = 800;

    public PhysicsSimulation(int entityCount) {
        entities = new ArrayList<>();
        quadtree = new Quadtree(0, new Rectangle(0, 0, width, height));
        threadPool = new ForkJoinPool(Runtime.getRuntime().availableProcessors());

        // Spawn instances with random positions and sizes
        for (int i = 0; i < entityCount; i++) {
            double radius = Math.random() * 6 + 4; // Radius between 4 and 10
            entities.add(new PhysicsObject(
                Math.random() * (width - 100) + 50,
                Math.random() * (height - 100) + 50,
                radius
            ));
        }
    }

    public void runEngineTick() {
        // Update positions
        for (PhysicsObject obj : entities) {
            obj.updateBounds(width, height);
        }

        // Rebuild Quadtree
        quadtree.clear();
        for (PhysicsObject obj : entities) {
            quadtree.insert(obj);
        }

        // Multi-threaded collision resolution
        ParallelPhysicsTask frameworkTask = new ParallelPhysicsTask(entities, 0, entities.size(), quadtree);
        threadPool.invoke(frameworkTask);
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);

        // Draw background
        g2.setColor(Color.BLACK);
        g2.fillRect(0, 0, width, height);

        // Draw particles
        g2.setColor(new Color(0, 255, 200));
        for (PhysicsObject obj : entities) {
            int d = (int) (obj.radius * 2);
            g2.fillOval((int) (obj.x - obj.radius), (int) (obj.y - obj.radius), d, d);
        }
    }

    public static void main(String[] args) {
        JFrame frame = new JFrame("Multi-threaded Physics Engine");
        PhysicsSimulation simulation = new PhysicsSimulation(1500); // 1,500 particles!

        simulation.setPreferredSize(new Dimension(1200, 800));
        frame.add(simulation);
        frame.pack();
        frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        frame.setLocationRelativeTo(null);
        frame.setVisible(true);

        // Simulation Loop running at ~60 FPS
        Timer timer = new Timer(16, e -> {
            simulation.runEngineTick();
            simulation.repaint(); // Redraw screen
        });
        timer.start();
    }
}

// 2. THE SPATIAL PARTITIONING STRUCTURE
class Quadtree {
    private final int MAX_OBJECTS = 10;
    private final int MAX_LEVELS = 5;
    private int level;
    private List<PhysicsObject> objects;
    private Rectangle bounds;
    private Quadtree[] nodes;

    public Quadtree(int pLevel, Rectangle pBounds) {
        this.level = pLevel;
        this.objects = new ArrayList<>();
        this.bounds = pBounds;
        this.nodes = new Quadtree[4];
    }

    public void clear() {
        objects.clear();
        for (int i = 0; i < nodes.length; i++) {
            if (nodes[i] != null) {
                nodes[i].clear();
                nodes[i] = null;
            }
        }
    }

    private void split() {
        int subWidth = (int) (bounds.getWidth() / 2);
        int subHeight = (int) (bounds.getHeight() / 2);
        int x = (int) bounds.getX();
        int y = (int) bounds.getY();

        nodes[0] = new Quadtree(level + 1, new Rectangle(x + subWidth, y, subWidth, subHeight));
        nodes[1] = new Quadtree(level + 1, new Rectangle(x, y, subWidth, subHeight));
        nodes[2] = new Quadtree(level + 1, new Rectangle(x, y + subHeight, subWidth, subHeight));
        nodes[3] = new Quadtree(level + 1, new Rectangle(x + subWidth, y + subHeight, subWidth, subHeight));
    }

    private int getIndex(PhysicsObject obj) {
        int index = -1;
        double verticalMidpoint = bounds.getX() + (bounds.getWidth() / 2);
        double horizontalMidpoint = bounds.getY() + (bounds.getHeight() / 2);

        boolean topQuadrant = (obj.y < horizontalMidpoint && obj.y + obj.radius * 2 < horizontalMidpoint);
        boolean bottomQuadrant = (obj.y > horizontalMidpoint);

        if (obj.x < verticalMidpoint && obj.x + obj.radius * 2 < verticalMidpoint) {
            if (topQuadrant) index = 1;
            else if (bottomQuadrant) index = 2;
        } else if (obj.x > verticalMidpoint) {
            if (topQuadrant) index = 0;
            else if (bottomQuadrant) index = 3;
        }
        return index;
    }

    public void insert(PhysicsObject obj) {
        if (nodes[0] != null) {
            int index = getIndex(obj);
            if (index != -1) {
                nodes[index].insert(obj);
                return;
            }
        }

        objects.add(obj);

        if (objects.size() > MAX_OBJECTS && level < MAX_LEVELS) {
            if (nodes[0] == null) {
                split();
            }

            int i = 0;
            while (i < objects.size()) {
                PhysicsObject curr = objects.get(i);
                int index = getIndex(curr);
                if (index != -1) {
                    objects.remove(i);
                    nodes[index].insert(curr);
                } else {
                    i++;
                }
            }
        }
    }

    public List<PhysicsObject> retrieve(List<PhysicsObject> returnObjects, PhysicsObject obj) {
        int index = getIndex(obj);
        if (index != -1 && nodes[0] != null) {
            nodes[index].retrieve(returnObjects, obj);
        }
        returnObjects.addAll(objects);
        return returnObjects;
    }
}

// 3. THE MULTI-THREADED TASK WORKER
class ParallelPhysicsTask extends RecursiveAction {
    private final Quadtree treeNode;
    private final List<PhysicsObject> allObjects;
    private final int startIdx;
    private final int endIdx;
    private static final int THRESHOLD = 100;

    public ParallelPhysicsTask(List<PhysicsObject> allObjects, int startIdx, int endIdx, Quadtree rootTree) {
        this.allObjects = allObjects;
        this.startIdx = startIdx;
        this.endIdx = endIdx;
        this.treeNode = rootTree;
    }

    @Override
    protected void compute() {
        int workloadSize = endIdx - startIdx;
        
        if (workloadSize <= THRESHOLD) {
            List<PhysicsObject> potentialColliders = new ArrayList<>();
            for (int i = startIdx; i < endIdx; i++) {
                PhysicsObject objA = allObjects.get(i);
                potentialColliders.clear();
                treeNode.retrieve(potentialColliders, objA);
                
                for (PhysicsObject objB : potentialColliders) {
                    if (objA != objB) {
                        resolveCollision(objA, objB);
                    }
                }
            }
        } else {
            int midpoint = startIdx + (workloadSize / 2);
            ParallelPhysicsTask leftTask = new ParallelPhysicsTask(allObjects, startIdx, midpoint, treeNode);
            ParallelPhysicsTask rightTask = new ParallelPhysicsTask(allObjects, midpoint, endIdx, treeNode);
            invokeAll(leftTask, rightTask);
        }
    }

    private void resolveCollision(PhysicsObject a, PhysicsObject b) {
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double distance = Math.sqrt(dx * dx + dy * dy);
        double minDistance = a.radius + b.radius;

        if (distance < minDistance && distance > 0) {
            double overlap = minDistance - distance;
            double nx = dx / distance;
            double ny = dy / distance;

            // Shift positions to fix clipping
            a.x -= nx * (overlap / 2);
            a.y -= ny * (overlap / 2);
            b.x += nx * (overlap / 2);
            b.y += ny * (overlap / 2);

            // Elastic bounce momentum swap
            double kx = a.vx - b.vx;
            double ky = a.vy - b.vy;
            double p = 2 * (nx * kx + ny * ky) / 2;

            a.vx -= p * nx;
            a.vy -= p * ny;
            b.vx += p * nx;
            b.vy += p * ny;
        }
    }
}

// 4. INDIVIDUAL PHYSICS ENTITY
class PhysicsObject {
    public double x, y;
    public double vx, vy;
    public double radius;

    public PhysicsObject(double x, double y, double radius) {
        this.x = x;
        this.y = y;
        this.radius = radius;
        this.vx = (Math.random() * 6) - 3;
        this.vy = (Math.random() * 6) - 3;
    }

    public void updateBounds(int width, int height) {
        vy += 0.15; // Gravity acceleration vector

        x += vx;
        y += vy;

        // Boundary containment calculations
        if (x - radius < 0) { x = radius; vx = -vx * 0.75; }
        if (x + radius > width) { x = width - radius; vx = -vx * 0.75; }
        if (y - radius < 0) { y = radius; vy = -vy * 0.75; }
        if (y + radius > height) { y = height - radius; vy = -vy * 0.75; }
    }
}