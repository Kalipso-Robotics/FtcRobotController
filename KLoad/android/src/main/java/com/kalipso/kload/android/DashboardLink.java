package com.kalipso.kload.android;

import com.kalipso.kload.HotNames;
import java.lang.annotation.Annotation;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Points FTC Dashboard's settings at the code that runs now. Without this, changing a value in the
 * dashboard after a hot load would change the old class and do nothing. Uses reflection so that
 * teams without the dashboard can still use K Load.
 */
final class DashboardLink implements KLoad.Listener {
    /** What the dashboard had before we changed it. Null means nothing. */
    private final Map<String, Object> before = new LinkedHashMap<String, Object>();
    private final ClassLoader app;
    private final HotNames names;

    DashboardLink(ClassLoader app, HotNames names) {
        this.app = app;
        this.names = names;
    }

    @Override
    public void switched(final List<Class<?>> classes) throws Exception {
        final Class<?> dashboard;
        try {
            dashboard = app.loadClass("com.acmerobotics.dashboard.FtcDashboard");
        } catch (ClassNotFoundException e) {
            return;
        }
        Object it = dashboard.getMethod("getInstance").invoke(null);
        if (it == null) return;
        final Map<String, Object> next = new LinkedHashMap<String, Object>();
        Class<? extends Annotation> config = app.loadClass("com.acmerobotics.dashboard.config.Config").asSubclass(Annotation.class);
        Method read = app.loadClass("com.acmerobotics.dashboard.config.reflection.ReflectionConfig")
                .getMethod("createVariableFromClass", Class.class);
        for (Class<?> c : classes) {
            Annotation a = c.getAnnotation(config);
            if (a == null || c.isAnnotationPresent(com.qualcomm.robotcore.eventloop.opmode.Disabled.class)) continue;
            String name = (String) config.getMethod("value").invoke(a);
            next.put(name.isEmpty() ? c.getSimpleName() : name, read.invoke(null, c));
        }

        Class<?> root = app.loadClass("com.acmerobotics.dashboard.config.variable.CustomVariable");
        Class<?> variable = app.loadClass("com.acmerobotics.dashboard.config.variable.ConfigVariable");
        final Method get = root.getMethod("getVariable", String.class);
        final Method put = root.getMethod("putVariable", String.class, variable);
        final Method remove = root.getMethod("removeVariable", String.class);
        final Method entries = root.getMethod("entrySet");
        Class<?> consumer = app.loadClass("com.acmerobotics.dashboard.CustomVariableConsumer");
        Object change = Proxy.newProxyInstance(app, new Class<?>[]{consumer}, new InvocationHandler() {
            @Override
            @SuppressWarnings("unchecked")
            public Object invoke(Object proxy, Method m, Object[] args) throws Throwable {
                if (!m.getName().equals("accept")) return m.invoke(this, args);
                Object tree = args[0];
                for (Map.Entry<String, Object> e : before.entrySet()) {
                    if (e.getValue() == null) remove.invoke(tree, e.getKey());
                    else put.invoke(tree, e.getKey(), e.getValue());
                }
                before.clear();
                for (Map.Entry<String, Object> e : next.entrySet()) {
                    before.put(e.getKey(), get.invoke(tree, e.getKey()));
                    put.invoke(tree, e.getKey(), e.getValue());
                }
                if (classes.isEmpty()) return null;
                // Installed settings that the pushed code no longer has. Changing them would do nothing.
                for (Map.Entry<?, ?> e : new ArrayList<Map.Entry<?, ?>>((Set<Map.Entry<?, ?>>) entries.invoke(tree))) {
                    String name = (String) e.getKey();
                    if (next.containsKey(name) || !isInstalledTeamCode(e.getValue())) continue;
                    before.put(name, e.getValue());
                    remove.invoke(tree, name);
                }
                return null;
            }
        });
        dashboard.getMethod("withConfigRoot", consumer).invoke(it, change);
    }

    /** True if these settings are the fields of a team class that a push replaces. The dashboard only keeps the fields. */
    private boolean isInstalledTeamCode(Object settings) throws ReflectiveOperationException {
        if (!settings.getClass().getSimpleName().equals("CustomVariable")) return false;
        Map<?, ?> fields = (Map<?, ?>) settings.getClass().getMethod("getValue").invoke(settings);
        if (fields == null) return false;
        for (Object v : fields.values()) {
            if (!v.getClass().getSimpleName().equals("BasicVariable")) continue;
            Object provider = read(v, "provider");
            if (!provider.getClass().getSimpleName().equals("FieldProvider")) return false;
            return names.isHot(((Field) read(provider, "field")).getDeclaringClass().getName());
        }
        return false;
    }

    private static Object read(Object from, String name) throws ReflectiveOperationException {
        Field f = from.getClass().getDeclaredField(name);
        f.setAccessible(true);
        return f.get(from);
    }
}
